using System;
using System.IO;
using System.Linq;
using System.Collections.Generic;
using System.Globalization;
using System.Runtime.InteropServices;
using SolidWorks.Interop.sldworks;

class LockingCore {
    static object[] Items(object v) {return v as object[] ?? new object[0];}
    static readonly CultureInfo Inv=CultureInfo.InvariantCulture;
    static double[] Transform(string role,double lift,double turn,double gap) {
        if(role.StartsWith("peer")){
            double h=Math.Sqrt(3)/2;
            return new[]{.5,h,0,h,-.5,0,0,0,-1,0,0,(107.12+gap)/1000,1,0,0,0};
        }
        bool moving=role=="active_hook";
        double a=moving?turn*Math.PI/180:0,c=Math.Cos(a),s=Math.Sin(a);
        return new[]{c,s,0,-s,c,0,0,0,1,0,0,moving?lift/1000:0,1,0,0,0};
    }

    static string Role(IComponent2 c) {
        bool hook=Path.GetFileName(c.GetPathName()).IndexOf("Hook",StringComparison.OrdinalIgnoreCase)>=0;
        double[] mat=(double[])c.Transform2.ArrayData;
        return (mat[8]<0?"peer_":"active_")+(hook?"hook":"cap");
    }

    static void Config(IModelDoc2 doc,string name) {
        if(doc.GetConfigurationByName(name)==null && doc.ConfigurationManager.AddConfiguration2(name,"","",0,"","",true)==null)
            throw new Exception("Cannot create "+name);
        if(doc.ConfigurationManager.ActiveConfiguration.Name!=name && !doc.ShowConfiguration2(name))
            throw new Exception("Cannot activate "+name);
    }

    [STAThread] static int Main(string[] args) {
        var sw=(ISldWorks)Marshal.GetActiveObject("SldWorks.Application");
        var previous=(IModelDoc2)sw.ActiveDoc;
        var old=previous==null?null:previous.GetTitle();
        IModelDoc2 doc=null;
        try {
            var target=Path.GetFullPath(args[0]);var hook=Path.GetFullPath(args[1]);var cap=Path.GetFullPath(args[2]);
            if(File.Exists(target)) throw new IOException("Target already exists");
            var states=File.ReadAllLines(args[3]).Select(l=>l.Split('\t')).ToArray();
            doc=(IModelDoc2)sw.NewDocument(args[4],0,0,0);
            if(doc==null) throw new Exception("Cannot create assembly");
            var asm=(IAssemblyDoc)doc;var math=(IMathUtility)sw.GetMathUtility();
            foreach(string role in new[]{"active_cap","active_hook","peer_cap","peer_hook"}) {
                string p=role.EndsWith("hook")?hook:cap;
                var added=Items(asm.AddComponents3(new[]{p},Transform(role,0,0,3),new[]{""})).Cast<IComponent2>().Single();
                if(added.IsFixed() && role!="active_cap"){
                    doc.ClearSelection2(true);added.Select4(false,null,false);asm.UnfixComponent();
                }
                if(role=="active_cap" && !added.IsFixed()){
                    doc.ClearSelection2(true);added.Select4(false,null,false);asm.FixComponent();
                }
                double[] rgb=role.EndsWith("hook")?new[]{.83,.54,.20}:new[]{.64,.72,.79};
                added.MaterialPropertyValues=rgb.Concat(new[]{.22,.77,.37,.23,0,0}).ToArray();
            }
            doc.ConfigurationManager.ActiveConfiguration.Name=states[0][0];
            foreach(var st in states){
                Config(doc,st[0]);
                var parts=Items(asm.GetComponents(true)).Cast<IComponent2>().ToDictionary(c=>Role(c));
                foreach(var item in parts.Where(p=>p.Key!="active_cap")){
                    var t=Transform(item.Key,double.Parse(st[1],Inv),double.Parse(st[2],Inv),double.Parse(st[3],Inv));
                    item.Value.Transform2=(MathTransform)math.CreateTransform(t);
                }
                if(!doc.ForceRebuild3(false)) throw new Exception("Rebuild failed "+st[0]);
            }
            Config(doc,"Locked");doc.ShowNamedView2("",7);doc.ViewZoomtofit2();
            int e=0,w=0;
            if(!doc.Extension.SaveAs3(target,0,1,null,null,ref e,ref w)||e!=0) throw new Exception("Save error "+e);
            sw.CloseDoc(doc.GetTitle());doc=null;
            doc=(IModelDoc2)sw.OpenDoc6(target,2,3,"",ref e,ref w);
            if(doc==null||e!=0) throw new Exception("Reopen error "+e);
            asm=(IAssemblyDoc)doc;
            var report=new List<string>{"state,native_components,interference_count,largest_intersection_mm3"};
            foreach(var st in states){
                Config(doc,st[0]);
                if(!doc.ForceRebuild3(false)) throw new Exception("Cold rebuild failed "+st[0]);
                var parts=Items(asm.GetComponents(true)).Cast<IComponent2>().ToDictionary(c=>Role(c));
                if(parts.Count!=4) throw new Exception("Four components required");
                foreach(var item in parts){
                    var expected=Transform(item.Key,double.Parse(st[1],Inv),double.Parse(st[2],Inv),double.Parse(st[3],Inv));
                    var got=(double[])item.Value.Transform2.ArrayData;
                    if(!String.Equals(item.Value.GetPathName(),item.Key.EndsWith("hook")?hook:cap,StringComparison.OrdinalIgnoreCase)
                       ||got.Zip(expected,(x,y)=>Math.Abs(x-y)).Max()>1e-8) throw new Exception(st[0]+" "+item.Key+" reference or pose");
                }
                var mgr=asm.InterferenceDetectionManager;
                try{
                    mgr.IgnoreHiddenBodies=false;mgr.TreatCoincidenceAsInterference=false;
                    var hits=Items(mgr.GetInterferences()).Cast<IInterference>().ToArray();
                    double max=hits.Length==0?0:hits.Max(i=>i.Volume)*1e9;
                    report.Add(st[0]+",4,"+hits.Length+","+max.ToString("R",Inv));
                }finally{mgr.Done();}
            }
            File.WriteAllLines(Path.ChangeExtension(target,".csv"),report);
            Console.WriteLine(String.Join(System.Environment.NewLine,report));
            return 0;
        }catch(Exception ex){Console.Error.WriteLine(ex);return 1;}
        finally{
            if(doc!=null) sw.CloseDoc(doc.GetTitle());
            if(old!=null){int err=0;sw.ActivateDoc3(old,false,0,ref err);}
        }
    }
}

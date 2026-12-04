using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using SolidWorks.Interop.sldworks;
using Environment = System.Environment;

class OriginalFootReview {
    static ISldWorks app;
    static string dir, spine, head, pair;
    static List<string> rootParts = new List<string>();
    static List<double[]> rootPoses = new List<double[]>();
    static readonly StringComparer paths=StringComparer.OrdinalIgnoreCase;
    static void Require(bool ok,string reason) { if(!ok) throw new InvalidOperationException(reason); }
    static IModelDoc2 Open(string p,int kind) {
        int e=0,w=0; var doc=(IModelDoc2)app.OpenDoc6(p,kind,3,"",ref e,ref w);
        Require(doc!=null && e==0,"Open "+p+" error "+e);return doc;
    }
    static void Save(IModelDoc2 d,string dest) {
        int e=0,w=0; Require(d.Extension.SaveAs3(dest,0,1,null,null,ref e,ref w)&&e==0,"Save "+dest+" "+e);
    }
    static IComponent2[] Components(IAssemblyDoc a,bool top) {
        return ((object[])a.GetComponents(top)).Cast<IComponent2>().Where(c=>!c.IsSuppressed()).ToArray();
    }
    static string ImportPart(string src,string file) {
        src=Path.GetFullPath(src);string path=Path.Combine(dir,file);
        if(!File.Exists(path)){ Console.WriteLine("Reading "+src);
            int e=0;var d=(IModelDoc2)app.LoadFile4(src,"r",app.GetImportFileData(src),ref e);
            Console.WriteLine("LoadFile4: "+e+" "+(d!=null)); Require(d!=null&&e==0,"Import "+src);Console.WriteLine("Saving "+path+" type "+d.GetType()); Save(d,path);app.CloseDoc(d.GetTitle());
        }
        return path;
    }
    static void NativeMount(string step) {
        if(!File.Exists(spine)) {
            int e=0; var d=(IModelDoc2)app.LoadFile4(step,"r",app.GetImportFileData(step),ref e);
            Require(d!=null&&e==0&&d is IPartDoc,"Import single mounting body");Save(d,spine);app.CloseDoc(d.GetTitle());
        }
        var part=Open(spine,1);var bodies=(object[])((IPartDoc)part).GetBodies2(0,false);
        Require(bodies!=null&&bodies.Length==1,"Mount must be a single solid");
        int code=0;var props=(double[])part.Extension.GetMassProperties2(2,out code,false);
        File.WriteAllText(Path.Combine(dir,"mount_volume_mm3.txt"),(props[3]*1e9).ToString("R",CultureInfo.InvariantCulture));
        app.CloseDoc(part.GetTitle());
    }
    static void CheckSolidVolumes(string upper,string clevis,string pins){
        var sources = new[]{spine,upper,clevis,pins};
        double[] stepVolumes={1393.6175695085,2939.5407223136,1301.7252745369,122.1390914272};
        var lines=new List<string>{"part,solid_count,sw_volume_mm3,step_volume_mm3"};
        for(int i=0;i<sources.Length;i++){
            var d=Open(sources[i],1);
            var solids=((object[])((IPartDoc)d).GetBodies2(0,false)).Cast<IBody2>().ToArray();
            int result=0;
            var volume=((double[])d.Extension.GetMassProperties2(2,out result,false))[3]*1e9;
            lines.Add(String.Join(",",Path.GetFileName(sources[i]),solids.Length,volume.ToString("R",CultureInfo.InvariantCulture),stepVolumes[i].ToString("R",CultureInfo.InvariantCulture)));
            File.WriteAllLines(Path.Combine(dir,"part_volumes.csv"),lines);
            Require(result==0&&solids.Length==(i==3?4:1)&&Math.Abs(volume-stepVolumes[i])<stepVolumes[i]*2e-5,"Converted geometry differs: "+sources[i]);
            app.CloseDoc(d.GetTitle());
        }
    }
    static void CheckFile(string file,int expected,bool allConfigs,List<string> rows) {
        var d=Open(file,2);var a=(IAssemblyDoc)d;
        string[] cfgs=allConfigs?(string[])d.GetConfigurationNames():new[]{d.ConfigurationManager.ActiveConfiguration.Name};
        foreach(string cfg in cfgs) {
            Console.WriteLine("Checking "+Path.GetFileName(file)+" "+cfg);
            if(d.ConfigurationManager.ActiveConfiguration.Name!=cfg)Require(d.ShowConfiguration2(cfg),"configuration "+cfg);a.ResolveAllLightWeightComponents(false);d.ForceRebuild3(false);
            var nodes=Components(a,false);int found=nodes.Count(n=>paths.Equals(n.GetPathName(),spine));
            int missing=nodes.Count(n=>n.GetModelDoc2()==null);
            var mgr=a.InterferenceDetectionManager;
            mgr.TreatCoincidenceAsInterference=false;mgr.TreatSubAssembliesAsComponents=false;mgr.IgnoreHiddenBodies=false;
            if(expected==4){
                var remaining=Components(a,true).ToList();
                double posError=0,rotError=0;
                for(int i=0;i<rootParts.Count;i++){
                    var target=rootPoses[i];
                    var best=remaining.Where(c=>paths.Equals(c.GetPathName(),rootParts[i]))
                        .Select(c=>new{component=c,v=(double[])c.Transform2.ArrayData})
                        .OrderBy(c=>c.v.Zip(target,(v,t)=>Math.Abs(v-t)).Max()).First();
                    for(int k=0;k<9;k++)rotError=Math.Max(rotError,Math.Abs(best.v[k]-target[k]));
                    for(int k=9;k<12;k++)posError=Math.Max(posError,1000*Math.Abs(best.v[k]-target[k]));
                    remaining.Remove(best.component);
                }
                File.WriteAllLines(Path.Combine(dir,"neutral_pose.csv"),new[]{"configuration,components,translation_error_mm,rotation_matrix_error",
                    String.Join(",",cfg,rootParts.Count,posError.ToString("R",CultureInfo.InvariantCulture),rotError.ToString("R",CultureInfo.InvariantCulture))});
                Require(remaining.Count==0&&rotError<.000001&&posError<.0001,"Neutral placements");
            }
            if(paths.Equals(file,pair)){
                string snapshot=Path.Combine(Path.GetTempPath(),"FE_current_snapshot","RT28AU_Docking_Pair_"+cfg+".tsv");
                var expectedPoses=File.ReadAllLines(snapshot).Select(l=>l.Split('\t')).ToDictionary(r=>r[0].Split('/')[0].Split('-').Last()+"/"+Path.GetFileNameWithoutExtension(r[1]),r=>r[2].Split(' ').Select(x=>double.Parse(x,CultureInfo.InvariantCulture)).ToArray());
                int matched=0;double posError=0,rotError=0;
                foreach(var c in nodes.Where(n=>n.GetModelDoc2() is IPartDoc)){
                    string key=c.Name2.Split('/')[0].Split('-').Last()+"/"+(paths.Equals(c.GetPathName(),spine)?"RT28AU_back_body":Path.GetFileNameWithoutExtension(c.GetPathName()));
                    var refPose=expectedPoses[key];var measured=(double[])c.GetTotalTransform(false).ArrayData;
                    for(int k=0;k<9;k++)rotError=Math.Max(rotError,Math.Abs(measured[k]-refPose[k]));
                    for(int k=9;k<12;k++)posError=Math.Max(posError,1000*Math.Abs(measured[k]-refPose[k]));matched++;
                }
                File.AppendAllText(Path.Combine(dir,"nine_state_pose.csv"),cfg+","+matched+","+posError.ToString("R",CultureInfo.InvariantCulture)+","+rotError.ToString("R",CultureInfo.InvariantCulture)+Environment.NewLine);
                Require(matched==expectedPoses.Count&&rotError<.000001&&posError<.0001,"Docking transforms "+cfg);
            }
            int hits;
            try{hits=mgr.GetInterferenceCount();}finally{mgr.Done();}
            rows.Add(String.Join(",",new[]{Path.GetFileName(file),cfg,found.ToString(),missing.ToString(),hits.ToString()}));
            File.WriteAllLines(Path.Combine(dir,"native_check.csv"),rows);
            Require(hits==0,"Interference in "+cfg+" / "+file);Require(found==expected&&missing==0,"Reference count or unresolved component in "+file);
        }
        app.CloseDoc(d.GetTitle());
    }
    [STAThread] static int Main(string[] args) {try {Run(args);return 0;}catch(Exception e){Console.Error.WriteLine("Operation failed HR "+e.HResult+" message: "+e.Message); Console.Error.WriteLine(e.StackTrace);return 2;}}
    static void Run(string[] args) {
        app=SolidWorksSession.Connect(int.Parse(args[0]));string root=Path.GetFullPath(args[1]);
        dir=Path.Combine(root,@"FootEndReview\original\SolidWorks");Directory.CreateDirectory(dir);
        string original=Path.Combine(root,@"solidworks\OriginalEnvelope\Native\OE_Neutral.SLDASM");
        string target=Path.Combine(dir,"OEF_FourLeg.SLDASM");
        spine=Path.Combine(dir,"OEF_CompactFootMount.SLDPRT");head=Path.Combine(dir,"OEF_Head.SLDASM");pair=Path.Combine(dir,"OEF_Docking_Pair.SLDASM");
        app.CommandInProgress=true;
        try {
            Console.WriteLine("Import mount"); NativeMount(Path.Combine(root,@"FootEndReview\original\oe_head_spine.step"));
            BuildNative.BuildDockConfigurations(app,Path.Combine(Path.GetTempPath(),"FE_current_snapshot"),spine,head,pair);
            Console.WriteLine("Import clevis and pins");string clevis=ImportPart(Path.Combine(root,@"FootEndReview/original/oe_square_clevis.step"),"OEF_SquareClevis.SLDPRT");
            string pins=ImportPart(Path.Combine(root,@"FootEndReview/original/oe_retained_pins.step"),"OEF_RetainedPins.SLDPRT");
            string upper=ImportPart(Path.Combine(root,@"FootEndReview/original/oe_upper_clearance.step"),"OEF_UpperPocket.SLDPRT");
            CheckSolidVolumes(upper,clevis,pins);
            var pathsToAdd=new List<string>();var poses=new List<double>();
            foreach(string line in File.ReadAllLines(args[3])) {
                var fields=line.Split(',');var tr=fields.Skip(1).Select(x=>double.Parse(x,CultureInfo.InvariantCulture)).ToArray();
                Require(tr.Length==16,"Transform");
                var sources=fields[0]=="lower"?new[]{head,clevis,pins}:fields[0]=="OE_Upper_cylinder"?new[]{upper}:new[]{Path.Combine(Path.GetDirectoryName(original),fields[0]+".SLDPRT")};
                foreach(var src in sources){pathsToAdd.Add(src);poses.AddRange(tr);rootParts.Add(src);rootPoses.Add(tr);}
            }
            Require(pathsToAdd.Count==17 && pathsToAdd.Count(p=>p==head)==4,"Reference instances");
            Console.WriteLine("Ready to insert reference geometry and four heads");
            if(!File.Exists(target)){
                var d=(IModelDoc2)app.NewDocument(Path.GetFullPath(args[2]),0,0,0);Require(d!=null,"New assembly from template");var a=(IAssemblyDoc)d;
                var items=(object[])a.AddComponents3(pathsToAdd.ToArray(),poses.ToArray(),pathsToAdd.Select(x=>"").ToArray());
                Require(items.Length==17,"Insert four feet");
                foreach(var comp in items.Cast<IComponent2>()){
                    if(paths.Equals(comp.GetPathName(),head))comp.ReferencedConfiguration="Captured";
                    if(!comp.IsFixed()){d.ClearSelection2(true);Require(comp.Select4(false,null,false),"Select for fix");a.FixComponent();}
                }
                d.ClearSelection2(true);d.ConfigurationManager.ActiveConfiguration.Name="Neutral";d.ShowNamedView2("",7);d.ViewZoomtofit2();Save(d,target);app.CloseDoc(d.GetTitle());
            }
            File.WriteAllText(Path.Combine(dir,"nine_state_pose.csv"),"configuration,components,translation_error_mm,rotation_matrix_error"+Environment.NewLine);var rows=new List<string>{"file,configuration,compact_mounts,unresolved,solid_interferences"};
            Console.WriteLine("Reopened-file audit");CheckFile(head,1,true,rows);CheckFile(pair,2,true,rows);CheckFile(target,4,false,rows);
        }finally{app.CommandInProgress=false;}
    }
}

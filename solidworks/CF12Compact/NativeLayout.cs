using System;
using System.IO;
using System.Linq;
using System.Xml.Linq;
using System.Globalization;
using System.Collections.Generic;
using SolidWorks.Interop.sldworks;
using SolidWorks.Interop.swconst;

class NativeLayout {
    static ISldWorks sw;
    static string folder, templates, scratch, auditFile;
    static IMathUtility math;
    static XElement manifest;
    static readonly CultureInfo inv = CultureInfo.InvariantCulture;
    static double[] Numbers(string text) { return text.Split(' ').Select(s=>double.Parse(s,inv)).ToArray(); }
    static void Require(bool success,string detail) { if(!success) throw new Exception(detail); }
    static void Save(IModelDoc2 doc,string path) {
        int e=0,w=0;
        Require(doc.Extension.SaveAs3(path,0,1,null,null,ref e,ref w) && e==0,"Save "+path+" "+e);
    }
    static string PathOf(string relative) { return Path.GetFullPath(Path.Combine(folder,relative)); }
    static IModelDoc2 New(bool part) {
        return (IModelDoc2)sw.NewDocument(Path.Combine(templates,part?"gb_part.prtdot":"gb_assembly.asmdot"),0,0,0);
    }
    static object[] Items(object value) { return value as object[] ?? new object[0]; }
    static void Part(XElement part) {
        string name=(string)part.Attribute("name"), path=PathOf("Parts/"+name+".SLDPRT");
        if(File.Exists(path)) return;
        IModelDoc2 doc;
        if(part.Elements("section").Any()){
            int err=0;string src=Path.Combine(scratch,name+".step");
            doc=(IModelDoc2)sw.LoadFile4(src,"r",sw.GetImportFileData(src),ref err);
            Require(doc!=null && err==0,"Shoulder brace import "+name);
        } else doc=New(true);
        var plane=doc.IFirstFeature();
        while(plane!=null && plane.GetTypeName2()!="RefPlane") plane=plane.IGetNextFeature();
        foreach(var sketch in part.Elements("profile")) {
            doc.ClearSelection2(true);
            Require(plane.Select2(false,0),"Front plane "+name);
            var sk=doc.SketchManager;
            sk.InsertSketch(true); sk.AddToDB=true;
            foreach(var loop in sketch.Elements()) {
                var v=Numbers(loop.Value).Select(n=>n*.001).ToArray();
                if(loop.Name=="circle") sk.CreateCircleByRadius(v[0],v[1],0,v[2]);
                else for(int i=0;i<v.Length;i+=2) {
                    int j=(i+2)%v.Length;
                    sk.CreateLine(v[i],v[i+1],0,v[j],v[j+1],0);
                }
            }
            sk.AddToDB=false;
            var feature=(IFeature)sk.ActiveSketch;
            sk.InsertSketch(true);doc.ClearSelection2(true);feature.Select2(false,0);
            double z=(double)sketch.Attribute("start")*.001;
            var boss=doc.FeatureManager.FeatureExtrusion3(true,false,false,0,0,(double)sketch.Attribute("depth")*.001,
                0,false,false,false,false,0,0,false,false,false,false,true,true,true,z==0?0:3,Math.Abs(z),z<0);
            Require(boss!=null,"Profile extrusion "+name);
            boss.Name=(string)sketch.Attribute("label");
        }
        var sections=part.Elements("section").ToArray();
        if(sections.Length>0){
            foreach(var section in sections){
                doc.ClearSelection2(true);
                var sk=doc.SketchManager;sk.Insert3DSketch(true);sk.AddToDB=true;
                var v=Numbers(section.Value).Select(x=>.001*x).ToArray();
                for(int i=0;i<v.Length;i+=3){
                    int j=(i+3)%v.Length;
                    sk.CreateLine(v[i],v[i+1],v[i+2],v[j],v[j+1],v[j+2]);
                }
                sk.AddToDB=false;var profile=(IFeature)sk.ActiveSketch;sk.Insert3DSketch(true);
                profile.Name="Mounting_section_"+(Array.IndexOf(sections,section)+1);
                doc.ClearSelection2(true);profile.Select2(false,0);doc.BlankSketch();
            }
        }
        var color=Numbers((string)part.Attribute("color"));
        doc.MaterialPropertyValues=color.Concat(new[]{.35,.8,.25,.25,0.0,0.0}).ToArray();
        Require(Items(((IPartDoc)doc).GetBodies2(0,false)).Length==1,"Not a single solid "+name);
        Save(doc,path);sw.CloseDoc(doc.GetTitle());
    }
    static void Servo(string source) {
        string path=PathOf("Parts/CC_CF12_6.SLDPRT");
        if(File.Exists(path))return;
        int e=0;
        var doc=(IModelDoc2)sw.LoadFile4(source,"r",sw.GetImportFileData(source),ref e);
        Require(doc!=null && e==0,"Servo import "+e);
        Save(doc,path);sw.CloseDoc(doc.GetTitle());
        var saved=(IModelDoc2)sw.OpenDoc6(path,1,1,"",ref e,ref e);
        int solids=Items(((IPartDoc)saved).GetBodies2(0,false)).Length;
        Require(solids==14,"Expected 14 CF12-6 solids, got "+solids);
        sw.CloseDoc(saved.GetTitle());
    }
    static double[] Pose(XElement item,string cfg) {
        var alt=item.Elements("at").FirstOrDefault(e=>(string)e.Attribute("cfg")==cfg);
        return Numbers(alt==null?(string)item.Attribute("pose"):alt.Value);
    }
    static IComponent2[] Children(IModelDoc2 doc) {
        return Items(((IAssemblyDoc)doc).GetComponents(true)).Cast<IComponent2>().ToArray();
    }
    static bool Matches(IComponent2 c,double[] v) {
        return ((double[])c.Transform2.ArrayData).Zip(v,(a,b)=>Math.Abs(a-b)).Max()<2e-7;
    }
    static void Assembly(XElement group) {
        string name=(string)group.Attribute("name"),path=PathOf(name+".SLDASM");
        var nodes=group.Elements("use").ToArray();
        var cfgs=((string)group.Attribute("cfg")).Split(' ');
        if(!File.Exists(path)) {
            var doc=New(false);
            var asm=(IAssemblyDoc)doc;
            var paths=nodes.Select(x=>PathOf((string)x.Attribute("src"))).ToArray();
            foreach(string p in paths)Require(File.Exists(p),"Missing "+p);
            var poses=nodes.SelectMany(x=>Pose(x,cfgs[0])).ToArray();
            var added=Items(asm.AddComponents3(paths,poses,paths.Select(x=>"").ToArray())).Cast<IComponent2>().ToArray();
            Require(added.Length==nodes.Length,"Component count "+name);
            for(int i=0;i<added.Length;i++) {
                var c=added[i];var item=nodes[i];
                Require(String.Equals(c.GetPathName(),paths[i],StringComparison.OrdinalIgnoreCase),"Add order "+name);
                c.Name2=(string)item.Attribute("id");
                item.SetAttributeValue("nativeName",c.Name2);
                string refcfg=(string)item.Attribute("refcfg");
                if(refcfg!=null)c.ReferencedConfiguration=refcfg;
                if(!c.IsFixed() && !item.Elements("at").Any()) {
                    doc.ClearSelection2(true);c.Select4(false,null,false);asm.FixComponent();
                }
            }
            doc.ConfigurationManager.ActiveConfiguration.Name=cfgs[0];
            foreach(var cfg in cfgs) {
                if(cfg!=cfgs[0])Require(doc.ConfigurationManager.AddConfiguration2(cfg,"","",0,"","",true)!=null,"Config "+cfg);
                foreach(var item in nodes.Where(x=>x.Elements("at").Any())) {
                    var c=Children(doc).Single(s=>s.Name2==(string)item.Attribute("nativeName"));
                    if(c.IsFixed()){doc.ClearSelection2(true);c.Select4(false,null,false);asm.UnfixComponent();}
                    c.Transform2=(MathTransform)math.CreateTransform(Pose(item,cfg));
                }
                doc.ForceRebuild3(false);
            }
            doc.ShowConfiguration2(cfgs[0]);doc.ShowNamedView2("",7);doc.ViewZoomtofit2();Save(doc,path);sw.CloseDoc(doc.GetTitle());
        }
        int error=0,warn=0;
        var reopened=(IModelDoc2)sw.OpenDoc6(path,2,1,"",ref error,ref warn);
        Require(reopened!=null && error==0,"Reopen "+path+" "+error);
        foreach(var cfg in cfgs) {
            if(reopened.ConfigurationManager.ActiveConfiguration.Name!=cfg)Require(reopened.ShowConfiguration2(cfg),"Reopen config");
            ((IAssemblyDoc)reopened).ResolveAllLightWeightComponents(false);
            var children=Children(reopened);
            Require(children.Length==nodes.Length,"Saved component count "+name);
            var unused=children.ToList();
            foreach(var item in nodes) {
                var c=unused.FirstOrDefault(x=>String.Equals(x.GetPathName(),PathOf((string)item.Attribute("src")),StringComparison.OrdinalIgnoreCase) && Matches(x,Pose(item,cfg)));
                Require(c!=null && c.GetModelDoc2()!=null,"Unresolved or misplaced "+name+"/"+cfg+"/"+(string)item.Attribute("id"));
                unused.Remove(c);
                if(item.Attribute("refcfg")!=null)Require(c.ReferencedConfiguration==(string)item.Attribute("refcfg"),"Wrong foot state");
            }
            File.AppendAllText(PathOf(auditFile),name+","+cfg+","+children.Length+",resolved_pose_verified\n");
        }
        sw.CloseDoc(reopened.GetTitle());
    }
    [STAThread] static int Main(string[] args) {
        folder=Path.GetFullPath(args[0]);templates=args[1];scratch=Path.GetDirectoryName(args[4]);
        manifest=XElement.Load(args[2]);
        auditFile=(string)manifest.Attribute("audit")??"native_checks.csv";
        int pref=(int)swUserPreferenceToggle_e.swMultiCAD_Enable3DInterconnect;
        bool original=false, renaming=false;
        int renamePref=(int)swUserPreferenceToggle_e.swExtRefUpdateCompNames;
        try {
            sw=SolidWorksSession.Connect(int.Parse(args[3]));math=(IMathUtility)sw.GetMathUtility();
            original=sw.GetUserPreferenceToggle(pref);renaming=sw.GetUserPreferenceToggle(renamePref);
            sw.SetUserPreferenceToggle(pref,false);sw.SetUserPreferenceToggle(renamePref,false);
            Directory.CreateDirectory(PathOf("Parts"));
            Servo(args[4]);
            foreach(var part in manifest.Elements("part")){Console.WriteLine((string)part.Attribute("name"));Part(part);}
            File.WriteAllText(PathOf(auditFile),"assembly,configuration,resolved_top_level,status\n");
            foreach(var group in manifest.Elements("assembly")){Console.WriteLine((string)group.Attribute("name"));Assembly(group);}
            return 0;
        } catch(Exception e){Console.Error.WriteLine(e);return 1;}
        finally {if(sw!=null){sw.SetUserPreferenceToggle(pref,original);sw.SetUserPreferenceToggle(renamePref,renaming);}}
    }
}

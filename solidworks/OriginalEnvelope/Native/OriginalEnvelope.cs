using System;
using System.IO;
using System.Linq;
using System.Xml.Linq;
using System.Globalization;
using System.Collections.Generic;
using SolidWorks.Interop.sldworks;

class OriginalEnvelope {
    static ISldWorks sw;
    static string folder,templates;
    static readonly CultureInfo inv=CultureInfo.InvariantCulture;
    static readonly Dictionary<string,double[]> expected=new Dictionary<string,double[]>();
    static readonly Dictionary<string,string> sources=new Dictionary<string,string>();
    static double sphere,rad,upper,lower;
    static void Check(bool ok,string msg){if(!ok)throw new InvalidOperationException(msg);}
    static object[] Items(object value){return value as object[] ?? new object[0];}
    static double[] V(string s){return s.Split(' ').Select(x=>double.Parse(x,inv)).ToArray();}
    static string FileOf(string name){return Path.Combine(folder,"OE_"+name+".SLDPRT");}
    static void Save(IModelDoc2 d,string path){
        int e=0,w=0;
        Check(d.Extension.SaveAs3(path,0,1,null,null,ref e,ref w) && e==0,"Save "+path+" "+e);
    }
    static void SketchEnd(IModelDoc2 d,ISketchManager sk,string name){
        var f=(IFeature)sk.ActiveSketch;sk.AddToDB=false;sk.InsertSketch(true);
        f.Name=name;d.ClearSelection2(true);Check(f.Select2(false,0),"Profile selection");
    }
    static void Part(string name){
        string path=FileOf(name);if(File.Exists(path))return;
        var d=(IModelDoc2)sw.NewDocument(Path.Combine(templates,"gb_part.prtdot"),0,0,0);
        Check(d!=null,"New part");
        try {
            var sk=d.SketchManager;
            if(name=="Port_frame"){
                sk.Insert3DSketch(true);sk.AddToDB=true;
                sk.CreateLine(0,0,0,.003,0,0);sk.CreateLine(0,0,0,0,.004,0);sk.CreateLine(0,0,0,0,0,.005);
                var f=(IFeature)sk.ActiveSketch;sk.AddToDB=false;sk.Insert3DSketch(true);f.Name="Dock_positive_X3_Y4_Z5_mm";
                f.Select2(false,0);d.UnblankSketch();d.ClearSelection2(true);
            }else{
                var plane=d.IFirstFeature();
                while(plane!=null && plane.GetTypeName2()!="RefPlane")plane=plane.IGetNextFeature();
                Check(plane!=null && plane.Select2(false,0),"Front plane");sk.InsertSketch(true);sk.AddToDB=true;
                if(name=="Body_sphere"){
                    var arc=sk.CreateArc(0,0,0,0,-sphere,0,0,sphere,0,1);
                    var shaft=sk.CreateLine(0,sphere,0,0,-sphere,0);
                    Check(arc!=null && shaft!=null,"Meridian");
                    SketchEnd(d,sk,"Sphere_meridian");
                    var sel=((ISelectionMgr)d.SelectionManager).CreateSelectData();sel.Mark=16;
                    Check(shaft.Select4(true,sel),"Sphere revolve axis");
                    var f=d.FeatureManager.FeatureRevolve2(true,true,false,false,false,false,0,0,2*Math.PI,0,
                            false,false,0,0,0,0,0,true,true,true);
                    Check(f!=null,"Sphere revolve");f.Name="Body_revolution";
                }else{
                    sk.CreateCircleByRadius(0,0,0,rad);
                    SketchEnd(d,sk,"Leg_section");
                    var f=d.FeatureManager.FeatureExtrusion3(true,false,false,0,0,name=="Upper_cylinder"?upper:lower,0,
                       false,false,false,false,0,0,false,false,false,false,true,true,true,0,0,false);
                    Check(f!=null,"Cylinder extrusion");f.Name="Cylinder_length";
                }
                d.MaterialPropertyValues=name=="Body_sphere"?new[]{.30,.55,.72,.5,.8,.3,.25,.45,0}:
                      name=="Upper_cylinder"?new[]{.16,.63,.52,.5,.8,.3,.25,.35,0}:new[]{.91,.55,.28,.5,.8,.3,.25,.35,0};
            }
            d.ShowNamedView2("",7);d.ViewZoomtofit2();Save(d,path);
        }finally{sw.CloseDoc(d.GetTitle());}
    }
    static void Add(string key,string source,double[] orientation,double[] xyz){
        expected[key]=orientation.Concat(xyz).Concat(new[]{1.0,0,0,0}).ToArray();sources[key]=FileOf(source);
    }
    static void ReadSource(string path){
        var root=XDocument.Load(path).Root;
        Func<string,XElement> link=name=>root.Elements("link").Single(e=>(string)e.Attribute("name")==name);
        Func<string,XElement> joint=name=>root.Elements("joint").Single(e=>(string)e.Attribute("name")==name);
        sphere=(double)link("base_link").Element("collision").Element("geometry").Element("sphere").Attribute("radius");
        var top=link("leg_1_upper").Element("collision").Element("geometry").Element("cylinder");
        rad=(double)top.Attribute("radius");upper=(double)top.Attribute("length");
        lower=(double)link("leg_1_lower").Element("collision").Element("geometry").Element("cylinder").Attribute("length");
        Add("Body","Body_sphere",new[]{1.0,0,0,0,1,0,0,0,1},new double[3]);
        for(int i=1;i<=4;i++){
            string leg="leg_"+i;
            var j=joint(leg+"_joint_1").Element("origin");
            var v=V((string)j.Attribute("rpy"));double a=v[0],b=v[1],c=v[2];Func<double,double> s=Math.Sin,k=Math.Cos;
            var o=new[]{k(c)*k(b),s(c)*k(b),-s(b),k(c)*s(b)*s(a)-s(c)*k(a),s(c)*s(b)*s(a)+k(c)*k(a),k(b)*s(a),
                        k(c)*s(b)*k(a)+s(c)*s(a),s(c)*s(b)*k(a)-k(c)*s(a),k(b)*k(a)};
            var dir=o.Skip(6).Take(3).ToArray();var basepos=V((string)j.Attribute("xyz"));
            double l=V((string)joint(leg+"_joint_2").Element("origin").Attribute("xyz"))[2];
            double dock=V((string)joint(leg+"_dock_frame_joint").Element("origin").Attribute("xyz"))[2];
            Add(leg+"_upper","Upper_cylinder",o,basepos);
            Add(leg+"_lower","Lower_cylinder",o,basepos.Zip(dir,(x,z)=>x+l*z).ToArray());
            Add(leg+"_port","Port_frame",o,basepos.Zip(dir,(x,z)=>x+(l+dock)*z).ToArray());
        }
    }
    static void Build(string path){
        if(File.Exists(path))return;
        var d=(IModelDoc2)sw.NewDocument(Path.Combine(templates,"gb_assembly.asmdot"),0,0,0);
        try{
            var asm=(IAssemblyDoc)d;var keys=expected.Keys.ToArray();
            var comps=Items(asm.AddComponents3(keys.Select(n=>sources[n]).ToArray(),
                          keys.SelectMany(n=>expected[n]).ToArray(),keys.Select(n=>"").ToArray())).Cast<IComponent2>().ToArray();
            Check(comps.Length==13,"13 frame children");
            foreach(var c in comps)if(!c.IsFixed()){d.ClearSelection2(true);Check(c.Select4(false,null,false),"Fix selection");asm.FixComponent();}
            d.ClearSelection2(true);d.ShowNamedView2("",7);d.ViewZoomtofit2();Save(d,path);
        }finally{sw.CloseDoc(d.GetTitle());}
    }
    static void CheckFrame(IModelDoc2 doc){
        var f=doc.IFirstFeature();
        while(f!=null && f.Name!="Dock_positive_X3_Y4_Z5_mm") f=f.IGetNextFeature();
        Check(f!=null,"Find dock axes");
        var sketch=(ISketch)f.GetSpecificFeature2();
        var lines=Items(sketch.GetSketchSegments()).Cast<ISketchLine>().ToList();
        Check(lines.Count==3,"Three dock axes");
        for(int i=0;i<3;i++){
            var target=new double[3];target[i]=.003+.001*i;
            var line=lines.Single(x=>{
                var start=(ISketchPoint)x.GetStartPoint2();var end=(ISketchPoint)x.GetEndPoint2();
                return new[]{start.X,start.Y,start.Z}.All(t=>Math.Abs(t)<1e-9) &&
                       new[]{end.X,end.Y,end.Z}.Zip(target,(a,b)=>Math.Abs(a-b)).Max()<1e-9;
            });
            lines.Remove(line);
        }
    }
    static void CheckSurfaces(IBody2 body,bool ball,double length){
        var faces=Items(body.GetFaces()).Cast<IFace2>().Select(f=>(ISurface)f.GetSurface()).ToArray();
        if(ball){
            Check(faces.Length>0 && faces.All(s=>s.IsSphere() && Math.Abs(((double[])s.SphereParams)[3]-sphere)<1e-9),"Sphere surface radius");
        }else{
            Check(faces.Length==3 && faces.Count(s=>s.IsPlane())==2 && faces.Any(s=>s.IsCylinder() &&
                      Math.Abs(((double[])s.CylinderParams)[6]-rad)<1e-9),"Cylinder surfaces");
        }
        double x,y,z;
        Check(body.GetExtremePoint(0,0,1,out x,out y,out z) && Math.Abs(z-(ball?sphere:length))<1e-9,"Positive Z cap");
        Check(body.GetExtremePoint(0,0,-1,out x,out y,out z) && Math.Abs(z-(ball?-sphere:0))<1e-9,"Negative Z cap");
    }
    static void Audit(string path){
        int e=0,w=0;var d=(IModelDoc2)sw.OpenDoc6(path,2,1,"",ref e,ref w);
        Check(d!=null&&e==0,"Reopen "+e);
        try{
            var asm=(IAssemblyDoc)d;asm.ResolveAllLightWeightComponents(false);d.ForceRebuild3(false);
            var children=Items(asm.GetComponents(true)).Cast<IComponent2>().ToList();Check(children.Count==13,"Children");
            var rows=new List<string>{"urdf_link,solidworks_instance,solid_count,geometry_check,volume_mm3,com_error_mm,rotation_max_error,x_mm,y_mm,z_mm,origin_radius_mm"};
            foreach(var pair in expected){
                var tr=pair.Value;
                var c=children.Single(x=>string.Equals(x.GetPathName(),sources[pair.Key],StringComparison.OrdinalIgnoreCase) &&
                        ((double[])x.Transform2.ArrayData).Zip(tr,(x1,x2)=>Math.Abs(x1-x2)).Max()<1e-7);
                children.Remove(c);Check(c.IsFixed()&&!c.IsSuppressed(),"Pose not fixed");
                var actual=(double[])c.Transform2.ArrayData;
                var part=(IPartDoc)c.GetModelDoc2();var bodies=Items(part.GetBodies2(0,false));double volume=0,com=0;
                bool port=pair.Key.EndsWith("_port");
                if(port){Check(bodies.Length==0,"Frame material");CheckFrame((IModelDoc2)part);}
                else{
                    Check(bodies.Length==1,"One solid per collision");
                    var prop=(double[])((IBody2)bodies[0]).GetMassProperties(1.0);
                    bool ball=pair.Key=="Body";double h=pair.Key.EndsWith("upper")?upper:lower;
                    CheckSurfaces((IBody2)bodies[0],ball,h);
                    volume=prop[3]*1e9;double target=(ball?4*Math.PI*sphere*sphere*sphere/3:Math.PI*rad*rad*h)*1e9;
                    com=1000*Math.Sqrt(prop[0]*prop[0]+prop[1]*prop[1]+Math.Pow(prop[2]-(ball?0:h/2),2));
                    Check(Math.Abs(volume-target)<.001 && com<.0001,"Geometry "+pair.Key+" "+volume+" "+com);
                }
                var p=actual.Skip(9).Take(3).Select(z=>z*1000).ToArray();
                string link=pair.Key=="Body"?"base_link":pair.Key.Replace("_port","_dock_frame");
                string checkedShape=port?"three_positive_axes":pair.Key=="Body"?"sphere":"cylinder_two_caps";
                rows.Add(link+","+c.Name2+","+bodies.Length+","+checkedShape+","+String.Join(",",new[]{volume,com,actual.Take(9).Zip(tr,(a,b)=>Math.Abs(a-b)).Max()}
                      .Concat(p).Concat(new[]{Math.Sqrt(p.Sum(x=>x*x))}).Select(x=>x.ToString("G12",inv))));
            }
            File.WriteAllLines(Path.Combine(folder,"reopen_check.csv"),rows);
        }finally{sw.CloseDoc(d.GetTitle());}
    }
    [STAThread] static int Main(string[] args){
        string previous=null;
        try{
            folder=args[0];templates=args[3];ReadSource(args[1]);sw=SolidWorksSession.Connect(int.Parse(args[2]));
            var active=sw.ActiveDoc as IModelDoc2;previous=active==null?null:active.GetTitle();
            string asm=Path.Combine(folder,"OE_Neutral.SLDASM");
            foreach(var p in sources.Values.Concat(new[]{asm}).Distinct())
                 Check(sw.GetOpenDocumentByName(p)==null,"Close the open reference first: "+p);
            foreach(var n in new[]{"Body_sphere","Upper_cylinder","Lower_cylinder","Port_frame"})Part(n);
            Build(asm);Audit(asm);Console.WriteLine("Verified nine solids and four dock frames.");return 0;
        }catch(Exception e){Console.Error.WriteLine(e);return 1;}
        finally{if(sw!=null && previous!=null){int e=0;sw.ActivateDoc3(previous,false,0,ref e);}}
    }
}

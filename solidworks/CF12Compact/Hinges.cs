using System;
using System.IO;
using System.Linq;
using System.Globalization;
using System.Collections.Generic;
using SolidWorks.Interop.sldworks;
using SolidWorks.Interop.swconst;

class Hinges {
    static ISldWorks sw;
    static IMathUtility math;
    static IModelDoc2 doc;
    static IAssemblyDoc asm;
    static IComponent2[] children;
    static object[] Items(object o){return o as object[]??new object[0];}
    static void Check(bool ok,string msg){if(!ok)throw new Exception(msg);}
    static IFace2[] Faces(IComponent2 c){
        var part=(IPartDoc)c.GetModelDoc2();
        return Items(part.GetBodies2(0,false)).Cast<IBody2>().SelectMany(b=>Items(b.GetFaces()).Cast<IFace2>()).ToArray();
    }
    static IEntity Entity(IComponent2 c,IFace2 f){return (IEntity)c.GetCorrespondingEntity(f);}
    static IFace2 Cylinder(IComponent2 c,double r){
        return Faces(c).First(f=>{var s=(ISurface)f.GetSurface();return s.IsCylinder() && Math.Abs(((double[])s.CylinderParams)[6]-r)<1e-7;});
    }
    static double[] Point(IComponent2 c,double[] v){
        return (double[])((IMathPoint)((IMathPoint)math.CreatePoint(v)).MultiplyTransform(c.GetTotalTransform(false))).ArrayData;
    }
    static void Mate(IComponent2 a,IFace2 f,IComponent2 b,IFace2 g,swMateType_e type,double d,string name){
        doc.ClearSelection2(true);
        var one=Entity(a,f);var two=Entity(b,g);
        Check(one!=null && two!=null && one.Select4(false,null) && two.Select4(true,null),"Select "+name);
        int status=0;
        var mate=asm.AddMate5((int)type,(int)swMateAlign_e.swMateAlignCLOSEST,false,d,d,d,1,1,0,0,0,false,false,0,out status);
        Check(mate!=null && status==(int)swAddMateError_e.swAddMateError_NoError,"Mate "+name+" "+status);
        ((IFeature)mate).Name=name;
    }
    static void Revolute(string first,string second,double radius,string name){
        var a=children.Single(x=>x.Name2==first);var b=children.Single(x=>x.Name2==second);
        var axis=Point(a,new[]{0.0,0.0,1.0}).Zip(Point(a,new double[3]),(x,y)=>x-y).ToArray();
        var pairs=from f in Faces(a) let s=(ISurface)f.GetSurface() where s.IsPlane()
                  let p=(double[])s.PlaneParams where Math.Abs(p[2])>.999
                  from g in Faces(b) let u=(ISurface)g.GetSurface() where u.IsPlane()
                  let q=(double[])u.PlaneParams where Math.Abs(q[2])>.999
                  let d=Math.Abs(Point(a,p.Skip(3).Take(3).ToArray()).Zip(Point(b,q.Skip(3).Take(3).ToArray()),(x,y)=>x-y).Zip(axis,(x,y)=>x*y).Sum())
                  orderby d select new {f,g,d};
        var axial=pairs.First();
        Mate(a,Cylinder(a,radius),b,Cylinder(b,radius),swMateType_e.swMateCONCENTRIC,0,name+"_axis");
        Mate(a,axial.f,b,axial.g,axial.d<1e-7?swMateType_e.swMateCOINCIDENT:swMateType_e.swMateDISTANCE,axial.d,name+"_axial");
    }
    static double[] Rotate(double[] home,double yaw,double pitch){
        double a=yaw*Math.PI/180,b=pitch*Math.PI/180;
        double ca=Math.Cos(a),sa=Math.Sin(a),cb=Math.Cos(b),sb=Math.Sin(b);
        double[,] local={{ca*cb,-sa,ca*sb},{sa*cb,ca,sa*sb},{-sb,0,cb}};
        var result=(double[])home.Clone();
        for(int i=0;i<3;i++)for(int j=0;j<3;j++){
            result[3*i+j]=0;for(int k=0;k<3;k++)result[3*i+j]+=local[k,i]*home[3*k+j];
        }
        return result;
    }
    static void Position(IComponent2 c,double[] tr){
        Check(c.SetTransformAndSolve2((MathTransform)math.CreateTransform(tr)),"Drive "+c.Name2);
        var current=(double[])c.Transform2.ArrayData;
        Check(current.Zip(tr,(a,b)=>Math.Abs(a-b)).Max()<1e-5,"Driven pose "+c.Name2);
    }
    [STAThread] static int Main(string[] args){
        sw=SolidWorksSession.Connect(int.Parse(args[1]));math=(IMathUtility)sw.GetMathUtility();
        try {
            bool full=args.Length>2;
            foreach(var v in full?new[]{"B"}:new[]{"B","A"}){
                string baseName="CC_"+v;
                string path=Path.Combine(args[0],baseName+(full?"_FourLeg_Mated":"_Articulated")+".SLDASM");
                string layout=Path.Combine(args[0],baseName+(full?"_FourLeg":"_Layout")+".SLDASM");
                if(!File.Exists(path))File.Copy(layout,path);
                int e=0,w=0;
                doc=(IModelDoc2)sw.OpenDoc6(path,2,1,"Neutral",ref e,ref w);
                Check(doc!=null && e==0,"Open "+path);asm=(IAssemblyDoc)doc;
                doc.ShowConfiguration2("Neutral");asm.ResolveAllLightWeightComponents(false);
                children=Items(asm.GetComponents(false)).Cast<IComponent2>().ToArray();
                var features=new List<string>();
                foreach(int leg in Enumerable.Range(1,full?4:1)){
                    string prefix=full?"L"+leg+"_":"";
                    string yaw=prefix+"Yaw",pitch=prefix+"Pitch";
                    features.AddRange(new[]{yaw+"_axis",yaw+"_axial",pitch+"_axis",pitch+"_axial"});
                    if(asm.FeatureByName(yaw+"_axis")!=null)continue;
                    Revolute(baseName+"_fixed-"+leg+"/CC_Radial_6800-1",baseName+"_carrier-"+leg+"/CC_Spindle_"+v+"-1",.005,yaw);
                    Revolute(baseName+"_carrier-"+leg+"/CC_Pitch_support_bearing-1","CC_Distal-"+leg+"/CC_Pitch_axle-1",.0025,pitch);
                }
                foreach(string cfg in (string[])doc.GetConfigurationNames()){
                    doc.ShowConfiguration2(cfg);doc.ForceRebuild3(false);
                    foreach(string feature in features){
                        var m=(IFeature)asm.FeatureByName(feature);
                        Check(m!=null && !((bool[])m.IsSuppressed2(1,null))[0],"Inactive mate "+feature+"/"+cfg);
                        bool warning;Check(m.GetErrorCode2(out warning)==0,"Mate error "+feature+"/"+cfg);
                    }
                }
                doc.ShowConfiguration2("Neutral");
                foreach(string cfg in (string[])doc.GetConfigurationNames())
                    if(cfg!="Neutral")Check(doc.DeleteConfiguration2(cfg),"Remove pose snapshot from drag copy "+cfg);
                var top=Items(asm.GetComponents(true)).Cast<IComponent2>().ToArray();
                foreach(int leg in Enumerable.Range(1,full?4:1)){
                    var carrier=top.Single(c=>c.Name2==baseName+"_carrier-"+leg);
                    var distal=top.Single(c=>c.Name2=="CC_Distal-"+leg);
                    var y=(double[])carrier.Transform2.ArrayData;var p=(double[])distal.Transform2.ArrayData;
                    Position(carrier,Rotate(y,12,0));Position(distal,Rotate(p,12,-17));
                    Position(carrier,y);Position(distal,p);
                }
                doc.ForceRebuild3(false);
                Check(doc.Save3(1,ref e,ref w) && e==0,"Save "+path);
                sw.CloseDoc(doc.GetTitle());doc=null;
                // Reuse the layout transform audit after reopening a second time.
                Console.WriteLine(v+" "+features.Count+" active mates saved");
            }
            return 0;
        }catch(Exception ex){Console.Error.WriteLine(ex);return 1;}
        finally{if(doc!=null)sw.CloseDoc(doc.GetTitle());}
    }
}

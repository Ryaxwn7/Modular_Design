using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Runtime.InteropServices;
using SolidWorks.Interop.sldworks;
using SolidWorks.Interop.swconst;

class CandidateAssembly {
    static ISldWorks sw;
    static IMathUtility math;
    static string root, output, work, template, head, pair, robot,revision;
    static string[][] parts,states;
    static Dictionary<string,string[]> poses;
    static readonly double[] Id={1,0,0,0,1,0,0,0,1,0,0,0,1,0,0,0};
    static readonly CultureInfo Inv=CultureInfo.InvariantCulture;
    static readonly HashSet<string> owned=new HashSet<string>(StringComparer.OrdinalIgnoreCase);
    static object[] Items(object a){return a as object[] ?? new object[0];}
    static double Num(string s){return double.Parse(s,Inv);}
    static void Check(bool ok,string message){if(!ok) throw new InvalidOperationException(message);}
    static string[][] Table(string name){return File.ReadAllLines(Path.Combine(work,name+".tsv")).Select(l=>l.Split('\t')).ToArray();}
    static IComponent2[] Components(IModelDoc2 d,bool top){return Items(((IAssemblyDoc)d).GetComponents(top)).Cast<IComponent2>().ToArray();}
    static void Track(IModelDoc2 d){owned.Add(d.GetTitle());}
    static void Close(IModelDoc2 d){string title=d.GetTitle();if(owned.Remove(title))sw.CloseDoc(title);}
    static IModelDoc2 Open(string path,int kind){
        Check(sw.GetOpenDocumentByName(path)==null,"Candidate is already open: "+path);
        int e=0,w=0;var d=(IModelDoc2)sw.OpenDoc6(path,kind,1,"",ref e,ref w);
        Check(d!=null && e==0,"Open "+path+" "+e);Track(d);return d;
    }
    static IModelDoc2 New(){
        var d=(IModelDoc2)sw.NewDocument(template,0,0,0);
        Check(d!=null,"Assembly template");Track(d);return d;
    }
    static void Save(IModelDoc2 d,string path){
        int e=0,w=0;string old=d.GetTitle();
        Check(d.Extension.SaveAs3(path,0,1,null,null,ref e,ref w)&&e==0,"Save "+path+" "+e);
        owned.Remove(old);Track(d);
    }
    static double Volume(IModelDoc2 d){
        var p=(IPartDoc)d;var body=(IBody2)Items(p.GetBodies2(0,false)).Single();
        Check(Items(p.GetBodies2(1,false)).Length==0 && (body.Check3==null||body.Check3.Count==0),"Invalid solid "+d.GetTitle());
        return ((double[])body.GetMassProperties(1))[3]*1e9;
    }
    static void Import(){
        Directory.CreateDirectory(Path.Combine(output,"Parts"));
        foreach(var p in parts.Where(p=>p[2]!="")){
            IModelDoc2 d;
            if(!File.Exists(p[3])){
                string source=Path.Combine(work,"RT_import_"+p[0]+".step");
                File.Copy(p[2],source,true);
                int e=0;d=(IModelDoc2)sw.LoadFile4(source,"r",sw.GetImportFileData(source),ref e);
                Check(d!=null && e==0,"Import "+p[0]+" "+e);Track(d);
                Check(Math.Abs(Volume(d)-Num(p[4]))<=Math.Max(.002,Num(p[4])*.0005),"Imported volume "+p[0]);
                Save(d,p[3]);Close(d);
            }
            d=Open(p[3],1);
            Check(Math.Abs(Volume(d)-Num(p[4]))<=Math.Max(.002,Num(p[4])*.0005),"Saved volume "+p[0]);Close(d);
        }
    }
    static void Config(IModelDoc2 d,string cfg,bool create){
        if(create && d.GetConfigurationByName(cfg)==null)
            Check(d.ConfigurationManager.AddConfiguration2(cfg,"","",0,"","",true)!=null,"Create "+cfg);
        if(d.ConfigurationManager.ActiveConfiguration.Name!=cfg)Check(d.ShowConfiguration2(cfg),"Activate "+cfg);
    }
    static IComponent2[] Add(IModelDoc2 d,string[] paths,double[] transforms){
        var added=Items(((IAssemblyDoc)d).AddComponents3(paths,transforms,paths.Select(p=>"").ToArray())).Cast<IComponent2>().ToArray();
        Check(added.Length==paths.Length,"Missing added component");return added;
    }
    static void Fix(IModelDoc2 d,IComponent2 c,bool fixedPart){
        if(c.IsFixed()==fixedPart)return;
        d.ClearSelection2(true);Check(c.Select4(false,null,false),"Select "+c.Name2);
        if(fixedPart)((IAssemblyDoc)d).FixComponent();else ((IAssemblyDoc)d).UnfixComponent();
    }
    static void Set(IComponent2 c,double[] tr){c.Transform2=(MathTransform)math.CreateTransform(tr);}
    static bool Matches(IComponent2 c,double[] tr){return ((double[])c.Transform2.ArrayData).Zip(tr,(x,y)=>Math.Abs(x-y)).Max()<1e-7;}
    static void BuildHead(){
        var d=New();string[] paths=parts.Select(p=>p[3]).ToArray();
        var added=Add(d,paths,paths.SelectMany(p=>Id).ToArray()).ToDictionary(c=>c.GetPathName(),StringComparer.OrdinalIgnoreCase);
        foreach(var p in parts)Fix(d,added[p[3]],p[1]=="fixed");
        d.ConfigurationManager.ActiveConfiguration.Name=states[0][0];
        HeadStates(d,true);
        Config(d,"Captured",false);d.ShowNamedView2("",7);d.ViewZoomtofit2();Save(d,head);Close(d);
    }
    static void HeadStates(IModelDoc2 d,bool configure){
        foreach(var s in states){
            Config(d,s[0],configure);
            var components=Components(d,true).ToDictionary(c=>c.GetPathName(),StringComparer.OrdinalIgnoreCase);
            Check(components.Count==parts.Length,"Component count "+s[0]);
            foreach(var p in parts){
                var c=components[p[3]];var pose=poses[s[0]+"/"+p[0]];
                bool active=pose[2]=="1";double[] tr=pose.Skip(3).Select(Num).ToArray();
                if(configure && c.IsSuppressed()==active)c.SetSuppression2(active?2:0);
                Check(c.IsSuppressed()!=active,"Suppression "+p[0]+" "+s[0]);
                if(!active)continue;
                if(configure && p[1]!="fixed")Set(c,tr);
                Check(Matches(c,tr),"Pose "+p[0]+" "+s[0]);
            }
            Check(d.ForceRebuild3(false),"Head rebuild "+s[0]);
        }
    }
    static double[] Peer(double gap){
        double h=Math.Sqrt(3)/2;
        return new[]{.5,h,0,h,-.5,0,0,0,-1,0,0,(107.12+gap)/1000,1,0,0,0};
    }
    static void BuildPair(){
        var d=New();Fix(d,Add(d,new[]{head},Id).Single(),true);
        Fix(d,Add(d,new[]{head},Peer(3)).Single(),false);
        d.ConfigurationManager.ActiveConfiguration.Name=states[0][0];
        foreach(var s in states){
            Config(d,s[0],true);
            var children=Components(d,true);var a=children.Single(c=>c.IsFixed());var b=children.Single(c=>!c.IsFixed());
            a.ReferencedConfiguration=s[0];b.ReferencedConfiguration="Captured";Set(b,Peer(Num(s[1])));
            Check(d.ForceRebuild3(false),"Pair rebuild "+s[0]);
        }
        Config(d,"Locked",false);d.ShowNamedView2("",7);d.ViewZoomtofit2();Save(d,pair);Close(d);
    }
    static void Clone(string source,string target,string[][] refs){
        if(File.Exists(target))return;
        string staging=Path.Combine(Path.GetDirectoryName(target),"staging_"+Path.GetFileName(target));
        File.Copy(source,staging,true);
        foreach(var r in refs)Check(sw.ReplaceReferencedDocument(staging,r[0],r[1]),"Reference "+r[0]+" in "+staging);
        File.Move(staging,target);
    }
    static string Old(int n,string type){return Path.Combine(root,"Robot","MD_FL"+n+"_"+type+".SLDASM");}
    static string NewLeg(int n,string type){return Path.Combine(output,revision+"_FL"+n+"_"+type+".SLDASM");}
    static void BuildRobot(){
        var refs=new List<string[]>();
        foreach(int n in Enumerable.Range(1,4)){
            Clone(Old(n,"Pitch"),NewLeg(n,"Pitch"),new[]{new[]{Path.Combine(root,"MD_Common_Head.SLDASM"),head}});
            Clone(Old(n,"Leg"),NewLeg(n,"Leg"),new[]{new[]{Old(n,"Pitch"),NewLeg(n,"Pitch")}});
            refs.Add(new[]{Old(n,"Leg"),NewLeg(n,"Leg")});
        }
        Clone(Path.Combine(root,"MD_FourLeg.SLDASM"),robot,refs.ToArray());
    }
    static string MeasureDockFace(IComponent2 receiver,string cfg,int leg,string[] datum){
        var doc=(IPartDoc)receiver.GetModelDoc2();
        var body=(IBody2)Items(doc.GetBodies2(0,false)).Single();
        double[] rim=null;
        foreach(IFace2 face in Items(body.GetFaces())){
            var surface=(ISurface)face.GetSurface();
            if(!surface.IsPlane())continue;
            var plane=(double[])surface.PlaneParams;
            if(Math.Abs(plane[2])<.999999 || Math.Abs(plane[5]-.05356)>1e-7)continue;
            foreach(IEdge edge in Items(face.GetEdges())){
                var curve=(ICurve)edge.GetCurve();
                if(curve==null || !curve.IsCircle())continue;
                var circle=(double[])curve.CircleParams;
                if(Math.Abs(circle[6]-.0065)<1e-7 && Math.Abs(circle[0])+Math.Abs(circle[1])<1e-7)rim=circle;
            }
        }
        Check(rim!=null,"Missing physical loading rim on leg "+leg);
        var center=(IMathPoint)math.CreatePoint(rim.Take(3).ToArray());
        var axis=(IMathVector)math.CreateVector(new[]{0.0,0.0,1.0});
        var xyz=(double[])((IMathPoint)center.MultiplyTransform(receiver.Transform2)).ArrayData;
        var normal=(double[])((IMathVector)axis.MultiplyTransform(receiver.Transform2)).ArrayData;
        xyz=xyz.Select(v=>v*1000).ToArray();
        double radial=Math.Sqrt(xyz.Sum(v=>v*v));
        double error=Math.Sqrt(xyz.Select((v,i)=>Math.Pow(v-Num(datum[2+i]),2)).Sum());
        Check(error<.001 && normal.Select((v,i)=>Math.Abs(v-Num(datum[5+i]))).Max()<1e-5,
              "Receiver datum differs from original "+cfg+" leg "+leg+" by "+error.ToString("R",Inv)+" mm");
        if(cfg=="Neutral")Check(Math.Abs(radial-99.91)<.001,"Neutral face radius on leg "+leg);
        return cfg+","+leg+","+string.Join(",",xyz.Concat(normal).Concat(new[]{radial,rim[6]*1000,error}).Select(v=>v.ToString("R",Inv)));
    }
    static void Audit(){
        var d=Open(head,2);HeadStates(d,false);Close(d);
        var report=new List<string>{"assembly,configuration,heads,interferences,with_candidate"};
        var faceReport=new List<string>{"configuration,leg,center_x_mm,center_y_mm,center_z_mm,normal_x,normal_y,normal_z,radius_from_origin_mm,front_rim_radius_mm,original_center_error_mm"};
        var baseline=File.ReadAllLines(Path.Combine(Path.GetDirectoryName(root),"FourLeg","docking_faces.csv")).Skip(1).Select(l=>l.Split(',')).ToArray();
        foreach(bool full in new[]{false,true}){
            d=Open(full?robot:pair,2);
            foreach(var cfg in full?new[]{"Folded","Neutral"}:states.Select(s=>s[0]).ToArray()){
                Config(d,cfg,false);((IAssemblyDoc)d).ResolveAllLightWeightComponents(false);
                Check(d.ForceRebuild3(false),"Reopen rebuild "+cfg);
                var active=Components(d,false).Where(c=>!c.IsSuppressed()).ToArray();
                var heads=active.Where(c=>String.Equals(c.GetPathName(),head,StringComparison.OrdinalIgnoreCase)).ToArray();
                Check(heads.Length==(full?4:2),"Candidate heads "+cfg+" "+heads.Length);
                if(full){
                    foreach(int n in Enumerable.Range(1,4)){
                        var leg=Components(d,true).Single(c=>String.Equals(c.GetPathName(),NewLeg(n,"Leg"),StringComparison.OrdinalIgnoreCase));
                        Check(heads.Count(c=>c.Name2.StartsWith(leg.Name2+"/") && c.ReferencedConfiguration=="Captured")==1,"Foot on leg "+n);
                        string receiverPath=parts.Single(p=>p[0]=="receiver_plate")[3];
                        var receiver=active.Single(c=>c.Name2.StartsWith(leg.Name2+"/") && String.Equals(c.GetPathName(),receiverPath,StringComparison.OrdinalIgnoreCase));
                        faceReport.Add(MeasureDockFace(receiver,cfg,n,baseline.Single(row=>row[0]==cfg && row[1]==n.ToString(Inv))));
                    }
                }else{
                    var a=heads.Single(c=>c.IsFixed());var b=heads.Single(c=>!c.IsFixed());
                    Check(a.ReferencedConfiguration==cfg && b.ReferencedConfiguration=="Captured" &&
                        Matches(a,Id) && Matches(b,Peer(Num(states.Single(s=>s[0]==cfg)[1]))),"Full pair position "+cfg);
                }
                var mgr=((IAssemblyDoc)d).InterferenceDetectionManager;
                try{
                    mgr.IgnoreHiddenBodies=false;mgr.TreatCoincidenceAsInterference=false;mgr.TreatSubAssembliesAsComponents=false;
                    var hits=Items(mgr.GetInterferences()).Cast<IInterference>().ToArray();
                    int changed=hits.Count(hit=>Items(hit.Components).Cast<IComponent2>().Any(c=>
                        c.GetPathName().StartsWith(output+Path.DirectorySeparatorChar,StringComparison.OrdinalIgnoreCase) ||
                        parts.Any(p=>String.Equals(p[3],c.GetPathName(),StringComparison.OrdinalIgnoreCase))));
                    report.Add((full?"four_leg":"pair")+","+cfg+","+heads.Length+","+hits.Length+","+changed);
                    File.WriteAllLines(Path.Combine(output,"native_assembly_check.csv"),report);
                    Console.WriteLine(report.Last());
                    Check(full?changed==0 && hits.Length==(cfg=="Neutral"?148:152):hits.Length==0,"Interference "+cfg);
                }finally{mgr.Done();}
            }
            if(full)File.WriteAllLines(Path.Combine(output,"native_docking_faces.csv"),faceReport);
            Close(d);
        }
    }
    [STAThread] static int Main(string[] args){
        string oldTitle=null;bool was=false;int pref=(int)swUserPreferenceToggle_e.swMultiCAD_Enable3DInterconnect;
        try{
            root=args[0];output=args[1];work=args[2];template=args[3];
            revision=new DirectoryInfo(output).Name;
            head=Path.Combine(output,revision+"_Common_Head.SLDASM");pair=Path.Combine(output,revision+"_Docking_Pair.SLDASM");
            robot=Path.Combine(output,revision+"_FourLeg.SLDASM");parts=Table("parts");states=Table("states");
            poses=Table("poses").ToDictionary(p=>p[0]+"/"+p[1]);
            int processId;
            int.TryParse(Environment.GetEnvironmentVariable("MAGDOCK_ASSEMBLY_SW_PID"),out processId);
            sw=SolidWorksSession.Connect(processId);math=(IMathUtility)sw.GetMathUtility();
            var old=(IModelDoc2)sw.ActiveDoc;oldTitle=old==null?null:old.GetTitle();
            was=sw.GetUserPreferenceToggle(pref);sw.SetUserPreferenceToggle(pref,false);
            if(args.Length==5){
                string replacement=parts.Single(p=>p[0]=="lift_rotor")[3];
                Check(!replacement.Equals(args[4],StringComparison.OrdinalIgnoreCase),"No updated hook was selected");
                Check(!Items(sw.GetDocuments()).Cast<IModelDoc2>().Any(d=>
                    string.Equals(d.GetPathName(),head,StringComparison.OrdinalIgnoreCase)),"Head is open for editing");
                string staging=Path.Combine(output,Guid.NewGuid().ToString("N")+".SLDASM");
                File.Copy(head,staging);
                try{
                    Check(sw.ReplaceReferencedDocument(staging,args[4],replacement),"Replace the verified hook reference");
                    File.Copy(head,Path.Combine(work,"original_head.SLDASM"));
                    File.Replace(staging,head,null);
                }finally{if(File.Exists(staging))File.Delete(staging);}
                var revised=Open(head,2);
                HeadStates(revised,true); Config(revised,"Captured",false);
                int error=0,warning=0;
                Check(revised.Save3(1,ref error,ref warning)&&error==0,"Save updated head "+error);
                Close(revised);
            }
            Import();if(!File.Exists(head))BuildHead();if(!File.Exists(pair))BuildPair();BuildRobot();Audit();return 0;
        }catch(Exception e){Console.Error.WriteLine(e);return 1;}
        finally{if(sw!=null){foreach(var title in owned.ToArray())sw.CloseDoc(title);sw.SetUserPreferenceToggle(pref,was);
            if(oldTitle!=null){int e=0;sw.ActivateDoc3(oldTitle,false,0,ref e);}}}
    }
}

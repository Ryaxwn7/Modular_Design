using System;
using System.IO;
using System.Linq;
using System.Globalization;
using System.Runtime.InteropServices;
using SolidWorks.Interop.sldworks;
using SolidWorks.Interop.swconst;

class ReceiverCandidate {
    static readonly CultureInfo Inv = CultureInfo.InvariantCulture;
    static double Volume(IModelDoc2 doc) {
        var part = (IPartDoc)doc;
        var solids = (object[])part.GetBodies2(0, false);
        if (solids == null || solids.Length != 1 || ((object[])part.GetBodies2(1, false) ?? new object[0]).Length != 0)
            throw new Exception("Expected one solid and zero sheets");
        var body = (IBody2)solids[0];
        var faults = body.Check3;
        if (faults != null && faults.Count != 0)
            throw new Exception("Invalid body: "+string.Join(", ",Enumerable.Range(0,faults.Count)
                     .Select(i=>((swFaultEntityErrorCode_e)faults.get_ErrorCode(i)).ToString()).ToArray()));
        int status;
        var properties=(double[])doc.Extension.GetMassProperties2(2,out status,false);
        if(status!=0 || properties==null || !(properties[3]>0)) throw new Exception("Mass properties error "+status);
        return properties[3]*1e9;
    }

    static IDimension MakeMouthFeature(ISldWorks sw, IModelDoc2 doc) {
        var plane = doc.IFirstFeature();
        while (plane != null && plane.GetTypeName2() != "RefPlane") plane = plane.IGetNextFeature();
        doc.ClearSelection2(true);
        if (plane == null || !plane.Select2(false, 0)) throw new Exception("Missing reference plane");
        var sk = doc.SketchManager;
        sk.InsertSketch(true);
        var xf = sk.ActiveSketch.ModelToSketchTransform;
        var math = (IMathUtility)sw.GetMathUtility();
        ISketchSegment master = null;
        for (int i = 0; i < 6; ++i) foreach (int side in new[]{-1,1}) {
            double angle = i * Math.PI / 3 + side * 1.24 / 5;
            var p = (IMathPoint)math.CreatePoint(new[]{.00591*Math.Cos(angle), .00591*Math.Sin(angle), 0});
            var xy = (double[])((IMathPoint)p.MultiplyTransform(xf)).ArrayData;
            sk.AddToDB = true;
            var circle = sk.CreateCircleByRadius(xy[0], xy[1], 0, .00016);
            sk.AddToDB = false;
            doc.ClearSelection2(true);
            ((ISketchPoint)((ISketchArc)circle).GetCenterPoint2()).Select4(false, null);
            doc.SketchAddConstraints("sgFIXED");
            doc.ClearSelection2(true);
            if (master == null) {
                master = circle;
                circle.Select4(false, null);
                if (doc.AddDiameterDimension2(xy[0]+.001,xy[1]+.001,0)==null) throw new Exception("Missing diameter");
            } else {
                master.Select4(false,null);
                circle.Select4(true,null);
                doc.SketchAddConstraints("sgSAMELENGTH");
            }
        }
        var pattern = (IFeature)sk.ActiveSketch;
        sk.InsertSketch(true);
        pattern.Name = "Mouth_corner_diameter_12x";
        doc.ClearSelection2(true);
        pattern.Select2(false,0);
        var cut = doc.FeatureManager.FeatureCut3(false,false,false,1,1,.12,.12,false,false,false,false,
                         0,0,false,false,false,false,false,true,true,false,false,false,0,0,false);
        if (cut == null) throw new Exception("Mouth relief cut failed");
        cut.Name = "Lock_mouth_corner_reliefs";
        return (IDimension)doc.Parameter("D1@" + pattern.Name);
    }

    static double PlaneHeight(IFace2 face) {
        var surf=(ISurface)face.GetSurface();
        if (!surf.IsPlane()) return double.NegativeInfinity;
        var p=(double[])surf.PlaneParams;
        return Math.Abs(p[2])>.999999 ? p[5] : double.NegativeInfinity;
    }

    static IDimension MakeTipFeature(IModelDoc2 doc) {
        var bodies=(object[])((IPartDoc)doc).GetBodies2(0,false);
        var body=(IBody2)bodies.Single();
        var faces=((object[])body.GetFaces()).Cast<IFace2>().ToArray();
        double z=faces.Select(f=>PlaneHeight(f)).Max();
        var top=faces.Where(f=>Math.Abs(PlaneHeight(f)-z)<1e-8).ToArray();
        if(top.Length<3) throw new Exception("Expected all three stud tops");
        doc.ClearSelection2(true);
        ((IEntity)top[0]).Select4(false,null);
        var sk=doc.SketchManager;
        sk.InsertSketch(true);
        doc.ClearSelection2(true);
        int count=0;
        foreach(var face in top) foreach(IEdge edge in (object[])face.GetEdges()) {
            var sides=((object[])edge.GetTwoAdjacentFaces2()).Cast<IFace2>();
            if(sides.Count(f=>Math.Abs(PlaneHeight(f)-z)<1e-8)!=1) continue;
            if(!((IEntity)edge).Select4(true,null)) throw new Exception("Cannot select tip contour");
            ++count;
        }
        if(count<9 || !sk.SketchUseEdge3(false,false)) throw new Exception("Cannot project tip contours");
        var profile=(IFeature)sk.ActiveSketch;
        sk.InsertSketch(true);
        profile.Name="Three_tip_contours";
        doc.ClearSelection2(true);
        profile.Select2(false,0);
        var boss=doc.FeatureManager.FeatureExtrusion3(true,false,false,0,0,.000025,0.0,
                    false,false,false,false,0.0,0.0,false,false,false,false,true,true,true,0,0.0,false);
        if(boss==null) throw new Exception("Tip extrusion failed");
        boss.Name="Three_hook_tip_height";
        return (IDimension)doc.Parameter("D1@"+boss.Name);
    }

    static IDimension MakeTopCut(ISldWorks sw, IModelDoc2 doc, bool rib, double inside=.005585, double depth=.000040) {
        var body=(IBody2)((object[])((IPartDoc)doc).GetBodies2(0,false)).Single();
        var faces=((object[])body.GetFaces()).Cast<IFace2>();
        var top=faces.OrderByDescending(PlaneHeight).First();
        double z=PlaneHeight(top);
        doc.ClearSelection2(true);
        if(!((IEntity)top).Select4(false,null)) throw new Exception("Cannot select tip top");
        var sk=doc.SketchManager;
        sk.InsertSketch(true);
        var math=(IMathUtility)sw.GetMathUtility();
        var origin=(IMathPoint)math.CreatePoint(new[]{0.0,0.0,z});
        var xy=(double[])((IMathPoint)origin.MultiplyTransform(sk.ActiveSketch.ModelToSketchTransform)).ArrayData;
        sk.AddToDB=true;
        foreach(double radius in rib?new[]{.007}:new[]{inside,.00615}) {
            var circle=sk.CreateCircleByRadius(xy[0],xy[1],0,radius);
            if(circle==null) throw new Exception("Missing top machining contour");
            doc.ClearSelection2(true);
            circle.Select4(false,null);
            doc.SketchAddConstraints("sgFIXED");
        }
        sk.AddToDB=false;
        var sketch=(IFeature)sk.ActiveSketch;
        sk.InsertSketch(true);
        sketch.Name=rib?"Hook_rib_machining_plane":"Outer_tip_cam_track";
        doc.ClearSelection2(true);sketch.Select2(false,0);
        var cut=doc.FeatureManager.FeatureCut3(true,false,false,0,0,rib?.000010:depth,0,false,false,false,false,
                     0,0,false,false,false,false,false,true,true,false,false,false,0,0,false);
        if(cut==null) throw new Exception("Hook top cut failed");
        cut.Name=rib?"Upper_hook_rib_finish":"Peer_cam_tip_clearance";
        return (IDimension)doc.Parameter("D1@"+cut.Name);
    }

    static IDimension MakePocketFillets(IModelDoc2 doc) {
        doc.ClearSelection2(true);
        var body=(IBody2)((object[])((IPartDoc)doc).GetBodies2(0,false)).Single();
        var mgr=(ISelectionMgr)doc.SelectionManager;
        var data=mgr.CreateSelectData();
        data.Mark=1;
        foreach(IEdge edge in (object[])body.GetEdges()) {
            var start=(IVertex)edge.GetStartVertex();
            var end=(IVertex)edge.GetEndVertex();
            if(start==null || end==null) continue;
            var a=(double[])start.GetPoint(); var b=(double[])end.GetPoint();
            double radial=Math.Sqrt(a[0]*a[0]+a[1]*a[1]);
            if(Math.Abs(radial-.006264)>1e-8 || Math.Abs(a[0]-b[0])+Math.Abs(a[1]-b[1])>1e-8 ||
                    Math.Abs(Math.Min(a[2],b[2])-.052850)>1e-8 || Math.Abs(Math.Max(a[2],b[2])-.052971)>1e-8) continue;
            if(!((IEntity)edge).Select4(true,data)) throw new Exception("Cannot select identified follower recess edge");
        }
        if (mgr.GetSelectedObjectCount2(1)!=6) throw new Exception("Expected six recess edges, selected "+mgr.GetSelectedObjectCount2(1));
        var fillet=(IFeature)doc.FeatureManager.FeatureFillet3((int)swFeatureFilletOptions_e.swFeatureFilletUniformRadius,
                .00010,0,0,(int)swFeatureFilletType_e.swFeatureFilletType_Simple,0,0,
                null,null,null,null,null,null,null);
        if (fillet==null) throw new Exception("Could not build follower recess fillets");
        fillet.Name="Follower_pocket_corner_6x";
        return (IDimension)doc.Parameter("D1@"+fillet.Name);
    }

    static IDimension MakeThrustRace(ISldWorks sw,IModelDoc2 doc,bool rotor) {
        double z=rotor?.052020:.052700;
        var plane=doc.IFirstFeature();
        while(plane!=null && plane.GetTypeName2()!="RefPlane") plane=plane.IGetNextFeature();
        doc.ClearSelection2(true);
        if(plane==null || !plane.Select2(false,0)) throw new Exception("Missing front datum");
        var reference=(IFeature)doc.FeatureManager.InsertRefPlane(8,z,0,0,0,0);
        if(reference==null) throw new Exception("Race datum plane failed");
        reference.Name="Inner_thrust_race_datum";
        doc.ClearSelection2(true);
        if(!reference.Select2(false,0)) throw new Exception("Cannot select race datum");
        var sk=doc.SketchManager;
        sk.InsertSketch(true);
        var math=(IMathUtility)sw.GetMathUtility();
        var transform=sk.ActiveSketch.ModelToSketchTransform;
        var origin=(IMathPoint)math.CreatePoint(new[]{0.0,0.0,z});
        var xy=(double[])((IMathPoint)origin.MultiplyTransform(transform)).ArrayData;
        var up=(IMathVector)math.CreateVector(new[]{0.0,0.0,1.0});
        var axis=(double[])((IMathVector)up.MultiplyTransform(transform)).ArrayData;
        if(Math.Abs(xy[2])>1e-8 || Math.Abs(axis[2])<.999999) throw new Exception("Incorrect race datum");
        foreach(double radius in rotor?new[]{.003755,.003875}:new[]{.003705,.003925}) {
            sk.AddToDB=true;
            var circle=sk.CreateCircleByRadius(xy[0],xy[1],0,radius);
            sk.AddToDB=false;
            doc.ClearSelection2(true);
            ((ISketchPoint)((ISketchArc)circle).GetCenterPoint2()).Select4(false,null);
            doc.SketchAddConstraints("sgFIXED");
            doc.ClearSelection2(true);
            circle.Select4(false,null);
            if(doc.AddDiameterDimension2(xy[0]+radius,xy[1]+radius,0)==null) throw new Exception("Missing race diameter");
        }
        var sketch=(IFeature)sk.ActiveSketch;
        sk.InsertSketch(true);
        sketch.Name="Inner_thrust_race_diameters";
        doc.ClearSelection2(true);
        sketch.Select2(false,0);
        var fm=doc.FeatureManager;
        var feature=rotor?fm.FeatureExtrusion3(true,false,axis[2]<0,0,0,.000115,0,false,false,false,false,0,0,false,false,false,false,true,true,true,0,0,false):
            fm.FeatureCut3(true,false,axis[2]>0,0,0,.000266,0,false,false,false,false,0,0,false,false,false,false,false,true,true,false,false,false,0,0,false);
        if(feature==null) throw new Exception("Inner thrust race feature failed");
        feature.Name="Inner_thrust_race";
        return (IDimension)doc.Parameter("D1@"+feature.Name);
    }

    [STAThread] static int Main(string[] args) {
        if(args.Length!=4 && args.Length!=5) throw new ArgumentException("blank STEP, new SLDPRT, expected mm3, material library, optional rotor");
        bool cam=args.Length==5 && args[4]=="rotor-cam";
        bool loadedCam=args.Length==5 && args[4]=="rotor-loaded-cam";
        bool rib=loadedCam || (args.Length==5 && args[4]=="rotor-rib");
        bool raceRotor=args.Length==5 && args[4]=="rotor-race";
        bool race=raceRotor || (args.Length==5 && args[4]=="receiver-race");
        bool mp35n=cam || rib || raceRotor || (args.Length==5 && args[4]=="rotor-mp35n");
        bool isRotor=mp35n || (args.Length==5 && args[4]=="rotor");
        bool pocket=args.Length==5 && args[4]=="receiver-pocket";
        if(args.Length==5 && !isRotor && !pocket && !race) throw new ArgumentException("Unknown part feature");
        double nominal=cam?.000040:(isRotor?.000025:.00032),trial=cam?.000030:(isRotor?.000035:.00030);
        string parameter=cam?"D1@Peer_cam_tip_clearance":(isRotor?"D1@Three_hook_tip_height":"D1@Mouth_corner_diameter_12x");
        if(pocket) { nominal=.00010;trial=.00012;parameter="D1@Follower_pocket_corner_6x"; }
        if(rib) { nominal=.000010;trial=.000004;parameter="D1@Upper_hook_rib_finish"; }
        if(loadedCam) { nominal=.000145;trial=.000137;parameter="D1@Peer_cam_tip_clearance"; }
        if(race) { nominal=raceRotor?.000115:.000266;trial=nominal+(raceRotor?.000008:-.000008);parameter="D1@Inner_thrust_race"; }
        string target=Path.GetFullPath(args[1]);
        if(File.Exists(target)) throw new IOException("Candidate already exists: "+target);
        var sw=(ISldWorks)Marshal.GetActiveObject("SldWorks.Application");
        int interconnect=(int)swUserPreferenceToggle_e.swMultiCAD_Enable3DInterconnect;
        int ask=(int)swUserPreferenceToggle_e.swInputDimValOnCreate;
        bool link=sw.GetUserPreferenceToggle(interconnect), prompt=sw.GetUserPreferenceToggle(ask);
        string dirs=sw.GetUserPreferenceStringValue(28);
        var active=(IModelDoc2)sw.ActiveDoc;
        string activeTitle=active==null?null:active.GetTitle();
        IModelDoc2 d=null;
        try {
            sw.SetUserPreferenceToggle(interconnect,false);
            sw.SetUserPreferenceToggle(ask,false);
            string source=Path.GetFullPath(args[0]);
            int e=0,w=0;
            d=race?(IModelDoc2)sw.OpenDoc6(source,1,1,"",ref e,ref w):(IModelDoc2)sw.LoadFile4(source,"r",sw.GetImportFileData(source),ref e);
            if(d==null || e!=0) throw new Exception("Stock open error "+e);
            string diagnosisExport=System.Environment.GetEnvironmentVariable("MAGDOCK_NATIVE_HEAL_EXPORT");
            if (!string.IsNullOrEmpty(diagnosisExport)) {
                var imported=(IPartDoc)d;
                var solids=imported.GetBodies2(0,false) as object[];
                if(solids==null || solids.Length!=1) throw new Exception("Import diagnosis requires one solid");
                var faults=((IBody2)solids[0]).Check3;
                if(faults!=null && faults.Count>0) {
                    var codes=Enumerable.Range(0,faults.Count)
                        .Select(i=>((swFaultEntityErrorCode_e)faults.get_ErrorCode(i)).ToString()).ToArray();
                    Console.WriteLine("Import diagnosis: {0}; result {1}",string.Join(", ",codes),
                                      imported.ImportDiagnosis(true,false,true,0));
                }
            }
            double blank=Volume(d);
            var dim=race?MakeThrustRace(sw,d,raceRotor):(cam||rib?MakeTopCut(sw,d,rib):(isRotor?MakeTipFeature(d):MakeMouthFeature(sw,d)));
            if(loadedCam) {
                if(dim==null || !d.ForceRebuild3(false)) throw new Exception("Rib machining failed before cam relief");
                dim=MakeTopCut(sw,d,false,.005565,nominal);
            }
            if(pocket) {
                if(dim==null || !d.ForceRebuild3(false)) throw new Exception("Mouth feature failed before filleting");
                double before=Volume(d);
                dim=MakePocketFillets(d);
                if(Math.Abs((Volume(d)-before)-.00160)>.00015) throw new Exception("Unexpected material added by six pocket fillets");
            }
            if(dim==null || !d.ForceRebuild3(false)) throw new Exception("Rebuild failed");
            double expected=double.Parse(args[2],Inv), v=Volume(d);
            Console.WriteLine("Native {0:R} mm3, expected {1:R} mm3",v,expected);
            if(Math.Abs(v-expected)>.003) {
                Console.WriteLine("Blank {0:R} mm3",blank);
                if(!string.IsNullOrEmpty(diagnosisExport)) {
                    d.ClearSelection2(true);
                    if(!d.Extension.SaveAs3(diagnosisExport,0,1,null,null,ref e,ref w) || e!=0)
                        throw new Exception("Cannot export the differing geometry for diagnosis: "+e);
                }
                throw new Exception("Volume mismatch");
            }
            dim.SystemValue=trial;
            d.ForceRebuild3(false);
            double edited=Volume(d);
            if(edited<=v+(pocket||rib?.0004:.005)) throw new Exception("Dimension edit failed to alter material");
            dim.SystemValue=nominal;
            d.ForceRebuild3(false);
            if(Math.Abs(Volume(d)-v)>.0001) throw new Exception("Restored geometry mismatch");
            string library=Path.GetFullPath(args[3]);
            string material=mp35n?"MP35N full-strength aged bar (AMS 5845)":"TIMETAL Ti-10V-2Fe-3Al (AMS 4984)";
            double density=mp35n?8410:4650;
            sw.SetUserPreferenceStringValue(28,Path.GetDirectoryName(library)+";"+dirs);
            var part=(IPartDoc)d;
            string cfg=d.ConfigurationManager.ActiveConfiguration.Name;
            part.SetMaterialPropertyName2(cfg,Path.GetFileName(library),material);
            d.ShowNamedView2("",7);
            d.ViewZoomtofit2();
            if(!d.Extension.SaveAs3(target,0,1,null,null,ref e,ref w) || e!=0) throw new Exception("Save error "+e);
            sw.CloseDoc(d.GetTitle());d=null;
            d=(IModelDoc2)sw.OpenDoc6(target,1,3,"",ref e,ref w);
            if(d==null || e!=0 || !d.ForceRebuild3(false)) throw new Exception("Reopen error "+e);
            dim=(IDimension)d.Parameter(parameter);
            double final=Volume(d);
            var mass=d.Extension.CreateMassProperty();
            string actualDb;
            if(dim==null || Math.Abs(dim.SystemValue-nominal)>1e-9 || Math.Abs(final-v)>.0001 ||
               ((IPartDoc)d).GetMaterialPropertyName2(cfg,out actualDb)!=material || Math.Abs(mass.Density-density)>.1)
                throw new Exception("Cold-open check failed");
            if (!string.IsNullOrEmpty(diagnosisExport)) {
                d.ClearSelection2(true);
                if(!d.Extension.SaveAs3(diagnosisExport,0,1,null,null,ref e,ref w) || e!=0)
                    throw new Exception("Cannot export the cold-open body for comparison: "+e);
            }
            File.WriteAllLines(Path.ChangeExtension(target,".csv"), new[]{
                "stage,editable_dimension_mm,volume_mm3,material,density_kg_m3",
                "blank,,"+blank.ToString("R",Inv)+",,","as_designed,"+(1000*nominal).ToString("R",Inv)+","+v.ToString("R",Inv)+",,",
                "edit_and_rebuild,"+(1000*trial).ToString("R",Inv)+","+edited.ToString("R",Inv)+",,",
                "restore_save_and_reopen,"+(1000*nominal).ToString("R",Inv)+","+final.ToString("R",Inv)+","+material+","+mass.Density.ToString("R",Inv)});
            return 0;
        } catch(Exception ex) {
            Console.Error.WriteLine(ex); return 1;
        } finally {
            if(d!=null) sw.CloseDoc(d.GetTitle());
            sw.SetUserPreferenceStringValue(28,dirs);
            sw.SetUserPreferenceToggle(interconnect,link); sw.SetUserPreferenceToggle(ask,prompt);
            if(activeTitle!=null){int err=0;sw.ActivateDoc3(activeTitle,false,0,ref err);}
        }
    }
}

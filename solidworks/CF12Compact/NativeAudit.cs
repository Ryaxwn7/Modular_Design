using System;
using System.Globalization;
using System.IO;
using System.Linq;
using SolidWorks.Interop.sldworks;

class NativeAudit {
    [STAThread] static int Main(string[] args) {
        var sw=SolidWorksSession.Connect(int.Parse(args[1]));
        var inv=CultureInfo.InvariantCulture;
        bool full=args.Length>2;
        using(var results=new StreamWriter(Path.Combine(args[0],full?"full_interferences.csv":"native_interferences.csv")))
        using(var summary=new StreamWriter(Path.Combine(args[0],full?"full_motion.csv":"native_motion.csv"))) {
            results.WriteLine("option,configuration,first,second,volume_mm3");
            summary.WriteLine("option,configuration,total_hits,cross_subassembly_hits,top_level_box_x_mm,top_level_box_y_mm,top_level_box_z_mm");
            foreach(var variant in full?new[]{"B_FourLeg","B_Pair"}:new[]{"B","A"}) {
                string path=Path.Combine(args[0],"CC_"+variant+(full?"":"_Layout")+".SLDASM");
                int e=0,w=0;
                var doc=(IModelDoc2)sw.OpenDoc6(path,2,1,"",ref e,ref w);
                if(doc==null || e!=0)throw new Exception("Open "+path+" "+e);
                var asm=(IAssemblyDoc)doc;
                foreach(var cfg in (string[])doc.GetConfigurationNames()) {
                    if(variant=="B_FourLeg" && !new[]{"Neutral","Step_04","Step_12","Folded"}.Contains(cfg))continue;
                    doc.ShowConfiguration2(cfg);asm.ResolveAllLightWeightComponents(false);doc.ForceRebuild3(false);
                    var mgr=asm.InterferenceDetectionManager;
                    int total=0,cross=0;
                    try {
                        mgr.IgnoreHiddenBodies=false;mgr.TreatCoincidenceAsInterference=false;
                        mgr.TreatSubAssembliesAsComponents=false;
                        var hits=(object[])mgr.GetInterferences()??new object[0];
                        foreach(IInterference hit in hits) {
                            var names=((object[])hit.Components).Cast<IComponent2>().Select(c=>c.Name2).ToArray();
                            if(names.Length!=2)throw new Exception("Unexpected pair "+names.Length);
                            double v=hit.Volume*1e9;
                            total++;if(names[0].Split('/')[0]!=names[1].Split('/')[0])cross++;
                            results.WriteLine(String.Join(",",new[]{variant,cfg,names[0],names[1],v.ToString("G12",inv)}));
                        }
                    } finally {mgr.Done();}
                    var b=(double[])asm.GetBox(0);
                    summary.WriteLine(String.Join(",",new[]{variant,cfg,total.ToString(),cross.ToString()}.Concat(
                        Enumerable.Range(0,3).Select(i=>((b[i+3]-b[i])*1000).ToString("F3",inv))).ToArray()));
                    results.Flush();summary.Flush();
                    Console.WriteLine(variant+"/"+cfg+" "+total+" solid overlaps");
                }
                sw.CloseDoc(doc.GetTitle());
            }
        }
        return 0;
    }
}

using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using SolidWorks.Interop.sldworks;

class CompareStates {
    static void Main(string[] args) {
        var app=SolidWorksSession.Connect(int.Parse(args[0]));
        int e=0,w=0;
        var path=Path.GetFullPath(args[1]);
        var src=args[2];
        var doc=(IModelDoc2)app.OpenDoc6(path,2,3,"",ref e,ref w);
        if(doc==null || e!=0) throw new Exception("Open failed "+e);
        var asm=(IAssemblyDoc)doc;
        try {
            using(var writer=new StreamWriter(args[3])) {
                writer.WriteLine("configuration,reference_parts,matched_parts,position_max_abs_mm,rotation_max_abs");
                foreach(string cfg in (string[])doc.GetConfigurationNames()) {
                    if(!doc.ShowConfiguration2(cfg))throw new Exception("activate "+cfg);
                    asm.ResolveAllLightWeightComponents(false);
                    doc.ForceRebuild3(false);
                    var expected=File.ReadAllLines(Path.Combine(src,"RT28AU_Docking_Pair_"+cfg+".tsv"))
                        .Select(l=>l.Split('\t')).ToDictionary(c=>c[0].Split('/')[0].Split('-').Last()+":"+Path.GetFileNameWithoutExtension(c[1]),c=>c[2].Split(' ').Select(s=>double.Parse(s,CultureInfo.InvariantCulture)).ToArray());
                    int count=0;double mm=0,rot=0;
                    foreach(IComponent2 c in (object[])asm.GetComponents(false)) {
                        if(c.IsSuppressed()||!(c.GetModelDoc2() is IPartDoc))continue;
                        string part=Path.GetFileNameWithoutExtension(c.GetPathName());
                        string key=c.Name2.Split('/')[0].Split('-').Last()+":"+(part=="FE_spine"?"RT28AU_back_body":part);
                        var pose=(double[])c.GetTotalTransform(false).ArrayData;
                        var target=expected[key];
                        count++;
                        rot=Math.Max(rot,Enumerable.Range(0,9).Max(i=>Math.Abs(pose[i]-target[i])));
                        mm=Math.Max(mm,1000*Enumerable.Range(9,3).Max(i=>Math.Abs(pose[i]-target[i])));
                    }
                    writer.WriteLine(String.Join(",",cfg,expected.Count,count,mm.ToString("R",CultureInfo.InvariantCulture),rot.ToString("R",CultureInfo.InvariantCulture)));writer.Flush();
                    if(count!=expected.Count || mm>1e-5 || rot>1e-7) throw new Exception("Stored transform differs from native baseline "+cfg+" "+mm+" "+rot);
                }
            }
        } finally {app.CloseDoc(doc.GetTitle());}
    }
}

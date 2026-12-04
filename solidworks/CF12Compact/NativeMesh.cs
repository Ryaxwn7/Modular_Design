using System;
using System.IO;
using System.Linq;
using System.Globalization;
using System.Collections.Generic;
using SolidWorks.Interop.sldworks;

class NativeMesh {
    [STAThread] static int Main(string[] args) {
        string folder=args[0],output=args[2];
        Directory.CreateDirectory(output);
        var sw=SolidWorksSession.Connect(int.Parse(args[1]));
        var inv=CultureInfo.InvariantCulture;
        var ids=new Dictionary<string,int>(StringComparer.OrdinalIgnoreCase);
        using(var parts=new StreamWriter(Path.Combine(output,"parts.tsv"))) {
            parts.WriteLine("id\tpath\tvolume_mm3\tcom_x_mm\tcom_y_mm\tcom_z_mm");
            foreach(var variant in new[]{"A","B"}) {
                int e=0,w=0;
                var model=(IModelDoc2)sw.OpenDoc6(Path.Combine(folder,"CC_"+variant+"_Layout.SLDASM"),2,1,"Neutral",ref e,ref w);
                if(model==null||e!=0)throw new Exception("Missing layout "+variant);
                model.ShowConfiguration2("Neutral");
                var asm=(IAssemblyDoc)model;asm.ResolveAllLightWeightComponents(false);
                using(var scene=new StreamWriter(Path.Combine(output,variant+".tsv"))) {
                    foreach(IComponent2 c in (object[])asm.GetComponents(false)) {
                        if(c.IsSuppressed())continue;
                        var doc=(IModelDoc2)c.GetModelDoc2();
                        if(doc==null)throw new Exception("Unresolved "+c.Name2);
                        var part=doc as IPartDoc;
                        if(part==null)continue;
                        string path=c.GetPathName();int id;
                        if(!ids.TryGetValue(path,out id)){
                            id=ids.Count;ids[path]=id;
                            var coords=(float[])part.GetTessTriangles(true);
                            if(coords==null||coords.Length%9!=0)throw new Exception("Mesh "+path);
                            using(var file=new BinaryWriter(File.Open(Path.Combine(output,id+".f32"),FileMode.Create))) {
                                foreach(float x in coords)file.Write(x*1000f);
                            }
                            int status;
                            var m=(double[])doc.Extension.GetMassProperties2(2,out status,false);
                            if(m==null||m[3]<=0)throw new Exception("Mass properties "+path);
                            parts.WriteLine(String.Join("\t",new[]{id.ToString(),Path.GetFileName(path),(m[3]*1e9).ToString("R",inv)}.Concat(
                                 m.Take(3).Select(x=>(x*1000).ToString("R",inv))).ToArray()));
                        }
                        var tr=(double[])c.GetTotalTransform(false).ArrayData;
                        scene.WriteLine(c.Name2+"\t"+id+"\t"+String.Join(" ",tr.Select(x=>x.ToString("R",inv)).ToArray()));
                    }
                }
                sw.CloseDoc(model.GetTitle());
            }
        }
        return 0;
    }
}

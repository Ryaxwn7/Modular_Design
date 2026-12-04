using System;
using System.IO;
using System.Linq;
using System.Globalization;
using SolidWorks.Interop.sldworks;
class Snapshot{
 [STAThread] static void Main(string[] a){
  var sw=SolidWorksSession.Connect(int.Parse(a[0]));string dir=a[1];Directory.CreateDirectory(dir);
  sw.CommandInProgress=true;int e=0,w=0;string input=a[2];var doc=(IModelDoc2)sw.OpenDoc6(input,2,3,"",ref e,ref w);if(doc==null||e!=0)throw new Exception("open "+e);
  string original=doc.ConfigurationManager.ActiveConfiguration.Name;
  var asm=(IAssemblyDoc)doc;asm.ResolveAllLightWeightComponents(false);
  foreach(string cfg in (string[])doc.GetConfigurationNames()){
   doc.ShowConfiguration2(cfg);doc.ForceRebuild3(false);
   using(var f=new StreamWriter(Path.Combine(dir,Path.GetFileNameWithoutExtension(input)+"_"+cfg+".tsv"))){
    foreach(IComponent2 c in (object[])asm.GetComponents(false)){
     if(c.IsSuppressed())continue; var m=(IModelDoc2)c.GetModelDoc2();if(!(m is IPartDoc))continue;
     string key=Path.GetFileNameWithoutExtension(c.GetPathName());string p=Path.Combine(dir,key+".step");
     if(!File.Exists(p)){string title=m.GetTitle();sw.ActivateDoc3(title,false,0,ref e);m.ClearSelection2(true);if(!m.Extension.SaveAs3(p,0,1,null,null,ref e,ref w))throw new Exception("export "+p+" "+e);sw.ActivateDoc3(doc.GetTitle(),false,0,ref e);sw.CloseDoc(title);}
     f.WriteLine(c.Name2+"\t"+c.GetPathName()+"\t"+String.Join(" ",((double[])c.GetTotalTransform(false).ArrayData).Select(x=>x.ToString("R",CultureInfo.InvariantCulture))));
    }
   }
  }
  doc.ShowConfiguration2(original);sw.CloseDoc(doc.GetTitle());sw.CommandInProgress=false;Console.WriteLine("done "+input);
 }
}


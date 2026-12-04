using System;
using System.IO;
using System.Linq;
using System.Globalization;
using System.Xml.Linq;
using SolidWorks.Interop.sldworks;
class Measure {
 static void Main(string[] args){
  var app=SolidWorksSession.Connect(int.Parse(args[0]));var dir=Path.GetFullPath(args[1]);int e=0,w=0;
  using(var f=new StreamWriter(Path.Combine(dir,"part_volumes.csv"))){
   f.WriteLine("part,native_solids,volume_mm3");
   foreach(var part in new[]{"spine","cheek_left","cheek_right","fasteners"}){
    var d=(IModelDoc2)app.OpenDoc6(Path.Combine(dir,"FE_"+part+".SLDPRT"),1,3,"",ref e,ref w);
    if(d==null||e!=0)throw new Exception("open "+part);
    var a=((object[])((IPartDoc)d).GetBodies2(0,false)).Cast<IBody2>().ToArray();
    if(a.Length!=(part=="fasteners"?4:1))throw new Exception(part+" solids "+a.Length);
    double v=a.Sum(b=>((double[])b.GetMassProperties(1))[3])*1e9;
    f.WriteLine(part+","+a.Length+","+v.ToString("R",CultureInfo.InvariantCulture));
    app.CloseDoc(d.GetTitle());
   }
  }
 }
}

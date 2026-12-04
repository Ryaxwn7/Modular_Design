using System;
using System.IO;
using System.Collections.Generic;
using System.Linq;
using System.Globalization;
using System.Xml.Linq;
using SolidWorks.Interop.sldworks;
class BuildNative {
 static ISldWorks sw; static string dir,cc,au;
 static string Target(string name){return Path.Combine(dir,name);}
 static void Verify(bool value,string msg){if(!value)throw new Exception(msg);}
 static string Part(string key){return Target("FE_"+key+".SLDPRT");}
 static string Asm(string key){return Target("FE_"+key+".SLDASM");}
 static void Save(IModelDoc2 d,string path){int e=0,w=0;Verify(d.Extension.SaveAs3(path,0,1,null,null,ref e,ref w)&&e==0,"save "+path+" "+e);}
 static void Import(string key){int e=0;string src=Path.Combine(Path.GetDirectoryName(dir),"parts",key+".step");var d=(IModelDoc2)sw.LoadFile4(src,"r",sw.GetImportFileData(src),ref e);Verify(d!=null&&e==0,"import "+key+" "+e);Save(d,Part(key));sw.CloseDoc(d.GetTitle());}
 static void Clone(string source,string target,string oldref,string newref){File.Copy(source,target,false);Verify(sw.ReplaceReferencedDocument(target,oldref,newref),"replace "+target);}
 static readonly double[] Id={1,0,0,0,1,0,0,0,1,0,0,0,1,0,0,0};
 static void Distal(){
  var manifest=XDocument.Load(Path.Combine(cc,"layout.xml")).Root.Elements("assembly").Single(n=>(string)n.Attribute("name")=="CC_Distal");
  var paths=new List<string>();var poses=new List<double>();var cfg=new List<string>();
  foreach(var item in manifest.Elements("use")){
   string name=(string)item.Attribute("id");
   if(new[]{"Fork_side_1","Fork_side_2","Fork_bridge","Tube_socket","Tube_extension","Carbon_square_tube"}.Contains(name))continue;
   paths.Add(name=="RT28AU_foot"?Asm("head"):Path.GetFullPath(Path.Combine(cc,(string)item.Attribute("src"))));
   poses.AddRange(((string)item.Attribute("pose")).Split(' ').Select(v=>double.Parse(v,CultureInfo.InvariantCulture)));
   cfg.Add((string)item.Attribute("refcfg"));
  }
  foreach(string name in new[]{"cheek_left","cheek_right","fasteners"}){paths.Add(Part(name));poses.AddRange(Id);cfg.Add(null);}
  string tpl=Path.Combine(Environment.GetFolderPath(Environment.SpecialFolder.CommonApplicationData),"SOLIDWORKS","SOLIDWORKS 2025","templates","gb_assembly.asmdot");
  var d=(IModelDoc2)sw.NewDocument(tpl,0,0,0);var asm=(IAssemblyDoc)d;
  var cs=((object[])asm.AddComponents3(paths.ToArray(),poses.ToArray(),paths.Select(p=>"").ToArray())).Cast<IComponent2>().ToArray();Verify(cs.Length==paths.Count,"insert");
  for(int i=0;i<cs.Length;i++){var c=cs[i];Verify(string.Equals(c.GetPathName(),paths[i],StringComparison.OrdinalIgnoreCase),"source "+c.GetPathName());if(cfg[i]!=null)c.ReferencedConfiguration=cfg[i];if(!c.IsFixed()){d.ClearSelection2(true);c.Select4(false,null,false);asm.FixComponent();}}
  d.ConfigurationManager.ActiveConfiguration.Name="Neutral";d.ForceRebuild3(false);d.ShowNamedView2("",7);d.ViewZoomtofit2();Save(d,Asm("distal"));sw.CloseDoc(d.GetTitle());
 }
 static void Check(string key,int wanted,string[] samples){
  int err=0,warn=0;var d=(IModelDoc2)sw.OpenDoc6(Asm(key),2,1,"",ref err,ref warn);Verify(d!=null&&err==0,"reopen "+key+" "+err);
  var asm=(IAssemblyDoc)d;var configs=(string[])d.GetConfigurationNames();using(var f=new StreamWriter(Target(key+"_reopen.csv"))){
   f.WriteLine("configuration,new_spines,unresolved,all_interferences");foreach(string c in configs){if(samples.Length>0&&!samples.Contains(c))continue;d.ShowConfiguration2(c);asm.ResolveAllLightWeightComponents(false);d.ForceRebuild3(false);
    var nodes=((object[])asm.GetComponents(false)).Cast<IComponent2>().Where(x=>!x.IsSuppressed()).ToArray();
    int count=nodes.Count(x=>x.GetPathName().Equals(Part("spine"),StringComparison.OrdinalIgnoreCase));
    int unresolved=nodes.Count(x=>x.GetModelDoc2()==null);
    Verify(count==wanted&&unresolved==0,"reopen count "+key+" "+count+" "+unresolved);
    var mgr=asm.InterferenceDetectionManager;int hits;try{mgr.IgnoreHiddenBodies=false;mgr.TreatCoincidenceAsInterference=false;mgr.TreatSubAssembliesAsComponents=false;
     var pairs=(object[])mgr.GetInterferences()??new object[0];hits=pairs.Length;
     foreach(IInterference p in pairs) Console.WriteLine(c+" "+String.Join(" / ",((object[])p.Components).Cast<IComponent2>().Select(x=>x.Name2))+" "+p.Volume*1e9);
    }finally{mgr.Done();}
    f.WriteLine(c+","+count+","+unresolved+","+hits);f.Flush();Console.WriteLine(key+" "+c+" "+hits);
   }
  }sw.CloseDoc(d.GetTitle());
 }
 [STAThread] static void Main(string[] args){sw=SolidWorksSession.Connect(int.Parse(args[0]));sw.CommandInProgress=true;
 try{dir=Path.GetFullPath(args[1]);Directory.CreateDirectory(dir);cc=Path.GetFullPath(args[2]);au=Path.GetFullPath(Path.Combine(cc,@"..\MagneticDock\Iterations\RT28AU"));
 foreach(string k in new[]{"spine","cheek_left","cheek_right","fasteners"})if(!File.Exists(Part(k)))Import(k);
 string orig=Path.Combine(au,"RT28AU_Common_Head.SLDASM");
 if(!File.Exists(Asm("head")))Clone(orig,Asm("head"),Path.Combine(au,@"Parts\RT28AU_back_body.SLDPRT"),Part("spine"));
 if(!File.Exists(Asm("docking_pair")))Clone(Path.Combine(au,"RT28AU_Docking_Pair.SLDASM"),Asm("docking_pair"),orig,Asm("head"));
 if(!File.Exists(Asm("distal")))Distal();
 if(!File.Exists(Asm("B_FourLeg")))Clone(Path.Combine(cc,"CC_B_FourLeg.SLDASM"),Asm("B_FourLeg"),Path.Combine(cc,"CC_Distal.SLDASM"),Asm("distal"));
 if(!File.Exists(Asm("B_Pair")))Clone(Path.Combine(cc,"CC_B_Pair.SLDASM"),Asm("B_Pair"),Path.Combine(cc,"CC_B_FourLeg.SLDASM"),Asm("B_FourLeg"));
 Check("distal",1,new string[0]);Check("docking_pair",2,new string[0]);Check("B_FourLeg",4,new[]{"Neutral","Step_04","Step_12","Folded"});Check("B_Pair",8,new string[0]);
 }finally{sw.CommandInProgress=false;}}
}

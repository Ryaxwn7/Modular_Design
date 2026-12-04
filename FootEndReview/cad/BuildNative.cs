using System;
using System.IO;
using System.Collections.Generic;
using System.Linq;
using System.Globalization;
using System.Xml.Linq;
using SolidWorks.Interop.sldworks;
class BuildNative {
 static ISldWorks sw; static string dir,cc;
 static string Target(string name){return Path.Combine(dir,name);}
 static void Verify(bool value,string msg){if(!value)throw new Exception(msg);}
 static string alternateSpine,alternateHead,alternatePair;
 static string Part(string key){return key=="spine"&&alternateSpine!=null?alternateSpine:Target("FE_"+key+".SLDPRT");}
 static string Asm(string key){if(key=="head"&&alternateHead!=null)return alternateHead;if(key=="docking_pair"&&alternatePair!=null)return alternatePair;return Target("FE_"+key+".SLDASM");}
 public static void BuildDockConfigurations(ISldWorks app,string snapshots,string spine,string head,string pair){
    sw=app;snap=snapshots;math=(IMathUtility)sw.GetMathUtility();
    alternateSpine=spine;alternateHead=head;alternatePair=pair;
    if(!File.Exists(head))MakeHead();
    if(!File.Exists(pair))MakePair();
 }
 static void Save(IModelDoc2 d,string path){int e=0,w=0;Verify(d.Extension.SaveAs3(path,0,1,null,null,ref e,ref w)&&e==0,"save "+path+" "+e);}
 static void Import(string key){int e=0;string src=Path.Combine(Path.GetDirectoryName(dir),"parts",key+".step");var d=(IModelDoc2)sw.LoadFile4(src,"r",sw.GetImportFileData(src),ref e);Verify(d!=null&&e==0,"import "+key+" "+e);Save(d,Part(key));sw.CloseDoc(d.GetTitle());}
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
  string tpl=Path.Combine(System.Environment.GetFolderPath(System.Environment.SpecialFolder.CommonApplicationData),"SOLIDWORKS","SOLIDWORKS 2025","templates","gb_assembly.asmdot");
  var d=(IModelDoc2)sw.NewDocument(tpl,0,0,0);var asm=(IAssemblyDoc)d;
  var cs=((object[])asm.AddComponents3(paths.ToArray(),poses.ToArray(),paths.Select(p=>"").ToArray())).Cast<IComponent2>().ToArray();Verify(cs.Length==paths.Count,"insert");
  for(int i=0;i<cs.Length;i++){var c=cs[i];Verify(string.Equals(c.GetPathName(),paths[i],StringComparison.OrdinalIgnoreCase),"source "+c.GetPathName());if(cfg[i]!=null)c.ReferencedConfiguration=cfg[i];if(!c.IsFixed()){d.ClearSelection2(true);c.Select4(false,null,false);asm.FixComponent();}}
  d.ConfigurationManager.ActiveConfiguration.Name="Neutral";d.ForceRebuild3(false);d.ShowNamedView2("",7);d.ViewZoomtofit2();Save(d,Asm("distal"));sw.CloseDoc(d.GetTitle());
 }
 static string[] states={"Approach","PilotGuided","Captured","Inserted","Locked","LoadedLocked","Released","Ejected","Withdrawn"};
 static string snap;
 static IMathUtility math;
 static Dictionary<string,string[]> StateRows(string cfg,string face){
  return File.ReadAllLines(Path.Combine(snap,"RT28AU_Docking_Pair_"+cfg+".tsv")).Select(row=>row.Split('\t')).Where(c=>c[0].StartsWith("RT28AU_Common_Head-"+face+"/")).ToDictionary(c=>c[1],c=>c,StringComparer.OrdinalIgnoreCase);
 }
 static double[] Numbers(string v){return v.Split(' ').Select(x=>double.Parse(x,CultureInfo.InvariantCulture)).ToArray();}
 static IModelDoc2 NewAssembly(){
  string tpl=Path.Combine(System.Environment.GetFolderPath(System.Environment.SpecialFolder.CommonApplicationData),"SOLIDWORKS","SOLIDWORKS 2025","templates","gb_assembly.asmdot");
  return (IModelDoc2)sw.NewDocument(tpl,0,0,0);
 }
 static void SetFixed(IModelDoc2 d,IComponent2 c,bool fix){
  if(c.IsFixed()==fix)return;
  d.ClearSelection2(true);Verify(c.Select4(false,null,false),"select "+c.Name2);if(fix)((IAssemblyDoc)d).FixComponent();else ((IAssemblyDoc)d).UnfixComponent();
 }
 static void Active(IModelDoc2 d,string cfg){
  if(d.GetConfigurationByName(cfg)==null)Verify(d.ConfigurationManager.AddConfiguration2(cfg,"","",0,"","",true)!=null,"config "+cfg);
  if(d.ConfigurationManager.ActiveConfiguration.Name!=cfg)Verify(d.ShowConfiguration2(cfg),"activate "+cfg);
 }
 static IComponent2[] Kids(IModelDoc2 d){return ((object[])((IAssemblyDoc)d).GetComponents(true)).Cast<IComponent2>().ToArray();}
 static void Place(IComponent2 c,double[] tr){
  c.Transform2=(MathTransform)math.CreateTransform(tr);
  Verify(((double[])c.Transform2.ArrayData).Zip(tr,(x,y)=>Math.Abs(x-y)).Max()<1e-7,"pose "+c.Name2);
 }
 static void MakeHead(){
  var all=states.ToDictionary(cfg=>cfg,cfg=>StateRows(cfg,"1"));
  var originals=all.Values.SelectMany(s=>s.Keys).Distinct(StringComparer.OrdinalIgnoreCase).ToArray();
  var mapping=originals.ToDictionary(p=>Path.GetFileNameWithoutExtension(p)=="RT28AU_back_body"?Part("spine"):p,p=>p,StringComparer.OrdinalIgnoreCase);
  var paths=mapping.Keys.ToArray();var d=NewAssembly();var asm=(IAssemblyDoc)d;
  var added=((object[])asm.AddComponents3(paths,paths.SelectMany(p=>Id).ToArray(),paths.Select(p=>"").ToArray())).Cast<IComponent2>().ToArray();
  Verify(added.Length==paths.Length,"head count");
  foreach(var c in added)SetFixed(d,c,c.GetPathName()==Part("spine"));
  d.ConfigurationManager.ActiveConfiguration.Name=states[0];
  foreach(string cfg in states){
   Active(d,cfg);var targets=all[cfg];
   foreach(var c in Kids(d)){
    var src=mapping[c.GetPathName()];bool present=targets.ContainsKey(src);
    if(c.IsSuppressed()==present)c.SetSuppression2(present?2:0);
    Verify(c.IsSuppressed()!=present,"suppress "+cfg);
    if(present&&!c.IsFixed())Place(c,Numbers(targets[src][2]));
   }
   Verify(d.ForceRebuild3(false),"head rebuild "+cfg);
  }
  Active(d,"Captured");Save(d,Asm("head"));sw.CloseDoc(d.GetTitle());
 }
 static void MakePair(){
  var d=NewAssembly();var asm=(IAssemblyDoc)d;var path=Asm("head");
  var first=(IComponent2)((object[])asm.AddComponents3(new[]{path},Id,new[]{""}))[0];SetFixed(d,first,true);
  var second=(IComponent2)((object[])asm.AddComponents3(new[]{path},Id,new[]{""}))[0];SetFixed(d,second,false);
  d.ConfigurationManager.ActiveConfiguration.Name=states[0];
  foreach(string cfg in states){
   Active(d,cfg);var ch=Kids(d);var active=ch.Single(k=>k.IsFixed());var passive=ch.Single(k=>!k.IsFixed());active.ReferencedConfiguration=cfg;passive.ReferencedConfiguration="Captured";
   var row=StateRows(cfg,"2").Values.Single(x=>Path.GetFileNameWithoutExtension(x[1])=="RT28AU_back_body");
   Place(passive,Numbers(row[2]));Verify(d.ForceRebuild3(false),"pair rebuild "+cfg);
  }
  Active(d,"Captured");Save(d,Asm("docking_pair"));sw.CloseDoc(d.GetTitle());
 } static double[] XmlPose(XElement item,string cfg){
   var alt=item.Elements("at").SingleOrDefault(e=>(string)e.Attribute("cfg")==cfg);
   return Numbers(alt==null?(string)item.Attribute("pose"):alt.Value);
 }
 static void RobotGroup(string key){
   var group=XDocument.Load(Path.Combine(cc,"full_layout.xml")).Root.Elements("assembly").Single(x=>(string)x.Attribute("name")=="CC_"+key);
   var cfgs=((string)group.Attribute("cfg")).Split(' ');var items=group.Elements("use").ToArray();var doc=NewAssembly();var asm=(IAssemblyDoc)doc;
   var paths=items.Select(x=>(string)x.Attribute("src")).Select(p=>p=="CC_Distal.SLDASM"?Asm("distal"):p=="CC_B_FourLeg.SLDASM"?Asm("B_FourLeg"):Path.GetFullPath(Path.Combine(cc,p))).ToArray();
   var poses=items.SelectMany(x=>XmlPose(x,cfgs[0])).ToArray();
   var added=((object[])asm.AddComponents3(paths,poses,paths.Select(p=>"").ToArray())).Cast<IComponent2>().ToArray();
   Verify(added.Length==paths.Length,"group insertion");var names=new List<string>();
   for(int j=0;j<added.Length;j++){
      var c=added[j];Verify(String.Equals(c.GetPathName(),paths[j],StringComparison.OrdinalIgnoreCase),"insertion order "+c.Name2);names.Add(c.Name2);
      var alt=(string)items[j].Attribute("refcfg");if(alt!=null)c.ReferencedConfiguration=alt;
      SetFixed(doc,c,!items[j].Elements("at").Any());
   }
   doc.ConfigurationManager.ActiveConfiguration.Name=cfgs[0];
   foreach(var cfg in cfgs){
     Active(doc,cfg);var ch=Kids(doc).ToDictionary(k=>k.Name2);
     for(int j=0;j<items.Length;j++)if(items[j].Elements("at").Any()){
        var c=ch[names[j]];SetFixed(doc,c,false);Place(c,XmlPose(items[j],cfg));
     }
     doc.ForceRebuild3(false);
   }
   Active(doc,cfgs[0]);doc.ShowNamedView2("",7);doc.ViewZoomtofit2();Save(doc,Asm(key));sw.CloseDoc(doc.GetTitle());
 } static void Check(string key,int wanted,string[] samples){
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
    Verify(hits==0,"assembly interference: "+key+" "+c);
   }
  }sw.CloseDoc(d.GetTitle());
 }
 [STAThread] static void Main(string[] args){sw=SolidWorksSession.Connect(int.Parse(args[0]));sw.CommandInProgress=true;
 try{snap=args[3];math=(IMathUtility)sw.GetMathUtility();dir=Path.GetFullPath(args[1]);Directory.CreateDirectory(dir);cc=Path.GetFullPath(args[2]);
 foreach(string k in new[]{"spine","cheek_left","cheek_right","fasteners"})if(!File.Exists(Part(k)))Import(k);
 if(!File.Exists(Asm("head")))MakeHead();
 if(!File.Exists(Asm("docking_pair")))MakePair();
 if(!File.Exists(Asm("distal")))Distal();
 if(!File.Exists(Asm("B_FourLeg")))RobotGroup("B_FourLeg");
 if(!File.Exists(Asm("B_Pair")))RobotGroup("B_Pair");
 if(args.Length<5){Check("distal",1,new string[0]);Check("docking_pair",2,new string[0]);}Check("B_FourLeg",4,new string[0]);Check("B_Pair",8,new string[0]);
 }finally{sw.CommandInProgress=false;}}
}

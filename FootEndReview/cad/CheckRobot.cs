using System;
using System.IO;
using System.Linq;
using System.Xml.Linq;
using System.Globalization;
using System.Collections.Generic;
using SolidWorks.Interop.sldworks;

class CheckRobot {
    static double[] Pose(XElement e,string name){
        var alt=e.Elements("at").FirstOrDefault(x=>(string)x.Attribute("cfg")==name);
        return (alt==null?(string)e.Attribute("pose"):alt.Value).Split(' ').Select(x=>double.Parse(x,CultureInfo.InvariantCulture)).ToArray();
    }
    static void Main(string[] args){
        var app=SolidWorksSession.Connect(int.Parse(args[0]));var dir=Path.GetFullPath(args[1]);
        var model=XDocument.Load(args[2]).Root;int e=0,w=0;
        using(var data=new StreamWriter(Path.Combine(dir,"robot_pose_check.csv"))){
            data.WriteLine("assembly,configuration,top_level_matched,max_abs_rotation,max_position_difference_mm");
            foreach(string key in new[]{"B_FourLeg","B_Pair"}){
                var plans=model.Elements("assembly").Single(x=>(string)x.Attribute("name")=="CC_"+key);
                var d=(IModelDoc2)app.OpenDoc6(Path.Combine(dir,"FE_"+key+".SLDASM"),2,3,"",ref e,ref w);
                if(d==null||e!=0)throw new Exception("open "+key+" "+e);
                var asm=(IAssemblyDoc)d;
                try{
                    foreach(string cfg in (string[])d.GetConfigurationNames()){
                        if(!d.ShowConfiguration2(cfg))throw new Exception(cfg);
                        asm.ResolveAllLightWeightComponents(false);d.ForceRebuild3(false);
                        var comps=((object[])asm.GetComponents(true)).Cast<IComponent2>().Where(x=>!x.IsSuppressed()).ToList();
                        var matched=0;double rd=0,td=0;
                        foreach(var plan in plans.Elements("use")){
                            var src=Path.GetFileName((string)plan.Attribute("src"));if(src=="CC_Distal.SLDASM")src="FE_distal.SLDASM";if(src=="CC_B_FourLeg.SLDASM")src="FE_B_FourLeg.SLDASM";
                            var target=Pose(plan,cfg);
                            var hits=comps.Where(c=>string.Equals(Path.GetFileName(c.GetPathName()),src,StringComparison.OrdinalIgnoreCase))
                                .Select(c=>new {c=c,v=(double[])c.Transform2.ArrayData}).OrderBy(k=>k.v.Zip(target,(a,b)=>Math.Abs(a-b)).Max()).ToList();
                            if(hits.Count==0)throw new Exception("missing "+key+" "+src);
                            var best=hits[0];rd=Math.Max(rd,Enumerable.Range(0,9).Max(i=>Math.Abs(best.v[i]-target[i])));td=Math.Max(td,1000*Enumerable.Range(9,3).Max(i=>Math.Abs(best.v[i]-target[i])));
                            comps.Remove(best.c);matched++;
                        }
                        data.WriteLine(String.Join(",",key,cfg,matched,rd.ToString("R",CultureInfo.InvariantCulture),td.ToString("R",CultureInfo.InvariantCulture)));data.Flush();
                        if(comps.Count!=0||rd>2e-7||td>1e-4)throw new Exception("placement mismatch "+key+" "+cfg+" "+td+" "+rd);
                    }
                }finally{app.CloseDoc(d.GetTitle());}
            }
        }
    }
}

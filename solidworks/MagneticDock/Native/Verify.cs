using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Runtime.InteropServices;
using SolidWorks.Interop.sldworks;

internal static class Verify
{
    private static ISldWorks app;
    private static string product;
    private static string headPath;
    private static string robotPath;
    private static readonly List<IModelDoc2> opened = new List<IModelDoc2>();
    private static readonly Dictionary<string, string> originalConfigs = new Dictionary<string, string>(StringComparer.OrdinalIgnoreCase);

    private static object[] Objects(object value) { return value as object[] ?? new object[0]; }
    private static void Require(bool ok, string message) { if (!ok) throw new InvalidOperationException(message); }
    private static string Label(IComponent2 component) { return Path.GetFileNameWithoutExtension(component.GetPathName()); }
    private static IComponent2[] Components(IModelDoc2 doc, bool top)
    {
        return Objects(((IAssemblyDoc)doc).GetComponents(top)).Cast<IComponent2>().ToArray();
    }
    private static IModelDoc2 Open(string path, int type)
    {
        int error = 0, warning = 0;
        var doc = app.OpenDoc6(path, type, 3, "", ref error, ref warning) as IModelDoc2;
        Require(doc != null && error == 0, "Open failed " + path + " error " + error);
        if (!originalConfigs.ContainsKey(path)) opened.Add(doc);
        return doc;
    }
    private static void Rebuild(IModelDoc2 doc, string cfg)
    {
        Require(doc.GetConfigurationByName(cfg) != null, "Missing configuration " + cfg);
        if (doc.ConfigurationManager.ActiveConfiguration.Name != cfg)
            Require(doc.ShowConfiguration2(cfg), "Could not activate " + cfg);
        ((IAssemblyDoc)doc).ResolveAllLightWeightComponents(false);
        Require(doc.ForceRebuild3(false), "Rebuild failed " + doc.GetTitle() + " " + cfg);
    }
    private static double SolidVolume(IModelDoc2 doc)
    {
        Require(doc != null, "Component is unresolved");
        if (doc.GetPathName().StartsWith(product + Path.DirectorySeparatorChar, StringComparison.OrdinalIgnoreCase)) {
            var dependencies = doc.GetDependencies2(false, false, false) as Array;
            Require(dependencies == null || dependencies.Length == 0, "External part dependency " + doc.GetPathName());
        }
        var part = (IPartDoc)doc;
        var bodies = Objects(part.GetBodies2(0, false));
        Require(bodies.Length == 1 && Objects(part.GetBodies2(1, false)).Length == 0, "Expected one solid in " + doc.GetTitle());
        var solid = (IBody2)bodies[0];
        var faults = solid.Check3;
        Require(faults == null || faults.Count == 0, "Solid check failed in " + doc.GetTitle());
        return ((double[])solid.GetMassProperties(1))[3] * 1e9;
    }
    private static int Interferences(IModelDoc2 doc, bool robot)
    {
        var manager = ((IAssemblyDoc)doc).InterferenceDetectionManager;
        manager.IgnoreHiddenBodies = false;
        manager.TreatCoincidenceAsInterference = false;
        manager.TreatSubAssembliesAsComponents = false;
        try {
            var hits = Objects(manager.GetInterferences()).Cast<IInterference>().ToArray();
            foreach (var hit in hits) {
                var parts = Objects(hit.Components).Cast<IComponent2>().ToArray();
                bool added = parts.Any(c => c.GetPathName().StartsWith(product + Path.DirectorySeparatorChar, StringComparison.OrdinalIgnoreCase));
                Require(robot && !added, "Unexpected interference " + String.Join(" / ", parts.Select(c => c.Name2)));
            }
            return hits.Length;
        } finally { manager.Done(); }
    }
    private static double[] MechanismPose(string role, double[] state)
    {
        double angle = 0, lift = 0, x = 0, y = 0;
        if (role == "tray" || role == "plunger") lift = state[1];
        if (role == "tray") angle = state[2];
        if (role == "pusher") lift = state[4];
        if (role == "drive") angle = state[3];
        if (role == "compound" || role == "pinion") {
            x = 4.5 * Math.Cos(Math.PI / 15);
            y = 4.5 * Math.Sin(Math.PI / 15);
            angle = 6 * state[3];
            if (role == "pinion") { x += 2.88 / Math.Sqrt(2); y += 2.88 / Math.Sqrt(2); angle = -18 * state[3]; }
        }
        double c = Math.Cos(angle * Math.PI / 180), s = Math.Sin(angle * Math.PI / 180);
        return new[] { c,s,0, -s,c,0, 0,0,1, (x*(1-c)+y*s)/1000, (y*(1-c)-x*s)/1000, lift/1000, 1 };
    }
    private static bool Enabled(string role, double[] state, double lockAngle)
    {
        bool ejected = state[4] > .01;
        bool seated = Math.Abs(state[3]) < .01 || Math.Abs(state[3] - lockAngle) < .01;
        if (role == "spring_rest") return !ejected;
        if (role == "spring_out") return ejected;
        if (role == "detent_rest") return seated;
        if (role == "detent_flex") return !seated;
        return true;
    }
    private static void CheckHead(Dictionary<string,double[]> states)
    {
        var volumes = new Dictionary<string, double>();
        var roles = new Dictionary<string, string>();
        foreach (var registry in new[] { "Geometry/geometry.csv", "Drive/drive.csv" })
            foreach (var line in File.ReadLines(Path.Combine(product, registry)).Skip(1)) {
                var columns = line.Split(',');
                volumes.Add("MD_" + columns[0], double.Parse(columns[3], CultureInfo.InvariantCulture));
                roles.Add("MD_" + columns[0], columns[1]);
            }
        var head = Open(headPath, 2);
        foreach (var cfg in states.Keys) {
            Rebuild(head, cfg);
            var children = Components(head, true);
            Require(children.Length == volumes.Count, "Wrong head component count " + cfg);
            foreach (var c in children) {
                var label = Label(c);
                Require(volumes.ContainsKey(label) && File.Exists(c.GetPathName()), "Missing head reference " + c.Name2);
                bool enabled = c.GetSuppression2() != 0;
                var role = roles[label];
                Require(enabled == Enabled(role, states[cfg], states["Locked"][3]), "Wrong suppression state " + cfg + " " + label);
                if (!enabled) continue;
                var actual = (double[])c.Transform2.ArrayData;
                Require(actual.Zip(MechanismPose(role, states[cfg]), (x,y) => Math.Abs(x-y)).Max() < 1e-7, "Wrong head mechanism pose " + cfg + " " + label);
                double v = SolidVolume(c.GetModelDoc2() as IModelDoc2);
                Require(Math.Abs(v - volumes[label]) <= Math.Max(.002, volumes[label] * .002), "Solid volume changed " + label);
            }
        }
        var ring = Components(head, true).Single(c => Label(c) == "MD_follower_cam_ring").GetModelDoc2() as IModelDoc2;
        var diameter = (IDimension)ring.Parameter("D1@Rivet_centres_R5_895_71_311");
        Require(diameter != null && Math.Abs(diameter.SystemValue - .00043) < 1e-9, "Nominal rivet diameter");
        var plate = (IModelDoc2)Components(head, true).Single(c => Label(c) == "MD_receiver_plate").GetModelDoc2();
        CheckBores(plate, "Magnet_bore_pattern", 6, 2.16);
        CheckBores(plate, "Pilot_receiver_pattern", 3, .760);
        var rotor = (IModelDoc2)Components(head, true).Single(c => Label(c) == "MD_lift_rotor").GetModelDoc2();
        string database;
        string material = ((IPartDoc)rotor).GetMaterialPropertyName2(rotor.ConfigurationManager.ActiveConfiguration.Name, out database);
        Require(material == "TIMETAL Ti-10V-2Fe-3Al (AMS 4984)", "Wrong lift rotor material " + material);
        var mass = rotor.Extension.CreateMassProperty();
        Require(Math.Abs(mass.Density - 4650) < .01 && Math.Abs(mass.Mass / mass.Volume - 4650) < .01, "Wrong lift rotor density");
        Console.WriteLine("Lift rotor {0}, density {1:F3} kg/m3, mass {2:F8} g", material, mass.Density, mass.Mass * 1000);
        Console.WriteLine("Head verified, {0} parts, {1} configurations, rivet bore 0.430 mm, six magnet bores 2.160 mm, three pilot bores 0.760 mm", volumes.Count, states.Count);
    }
    private static void CheckBores(IModelDoc2 part, string name, int count, double diameter)
    {
        var dimension = (IDimension)part.Parameter("D1@" + name);
        Require(dimension != null && Math.Abs(dimension.SystemValue * 1000 - diameter) < .00001, "Wrong driving dimension " + name);
        var pattern = (IFeature)((IPartDoc)part).FeatureByName(name);
        var sketch = (ISketch)pattern.GetSpecificFeature2();
        var circles = Objects(sketch.GetSketchSegments()).Cast<ISketchArc>().ToArray();
        Require(circles.Length == count && circles.All(c => Math.Abs(c.GetRadius() * 2000 - diameter) < .00001), "Wrong pattern size " + name);
    }
    private static void CheckPair(Dictionary<string, double> gaps)
    {
        var pair = Open(Path.Combine(product, "MD_Docking_Pair.SLDASM"), 2);
        foreach (var item in gaps) {
            Rebuild(pair, item.Key);
            var children = Components(pair, true).OrderBy(c => ((double[])c.Transform2.ArrayData)[11]).ToArray();
            Require(children.Length == 2 && children.All(c => String.Equals(c.GetPathName(), headPath, StringComparison.OrdinalIgnoreCase)), "Wrong pair references");
            Require(children[0].ReferencedConfiguration == item.Key && children[1].ReferencedConfiguration == "Captured", "Wrong head states " + item.Key);
            var a = (double[])children[0].Transform2.ArrayData;
            var b = (double[])children[1].Transform2.ArrayData;
            double[] targetA = { 1,0,0, 0,1,0, 0,0,1, 0,0,0, 1 };
            double[] targetB = { .5,Math.Sqrt(3)/2,0, Math.Sqrt(3)/2,-.5,0, 0,0,-1, 0,0,(107.12 + item.Value)/1000, 1 };
            Require(a.Zip(targetA, (x,y) => Math.Abs(x-y)).Max() < 1e-7 && b.Zip(targetB, (x,y) => Math.Abs(x-y)).Max() < 1e-7, "Wrong pair pose " + item.Key);
            Interferences(pair, false);
            Console.WriteLine("Pair {0}, gap {1:F4} mm, zero interferences", item.Key, item.Value);
        }
    }
    private static void CheckRobot()
    {
        var robot = Open(robotPath, 2);
        foreach (var cfg in new[] { "Folded", "Neutral" }) {
            Rebuild(robot, cfg);
            var all = Components(robot, false).Where(c => c.GetSuppression2() != 0).ToArray();
            string tree = Directory.GetParent(product).FullName + Path.DirectorySeparatorChar;
            foreach (var c in all)
                Require(c.GetPathName().StartsWith(tree, StringComparison.OrdinalIgnoreCase) && File.Exists(c.GetPathName()), "Reference outside the delivered tree or missing " + c.GetPathName());
            var parts = all.Where(c => String.Equals(Path.GetExtension(c.GetPathName()), ".SLDPRT", StringComparison.OrdinalIgnoreCase)).ToArray();
            foreach (var c in parts.GroupBy(c => c.GetPathName(), StringComparer.OrdinalIgnoreCase).Select(g => g.First())) {
                Require(File.Exists(c.GetPathName()), "Missing " + c.Name2);
                SolidVolume(c.GetModelDoc2() as IModelDoc2);
            }
            for (int leg = 1; leg <= 4; leg++) {
                var branch = all.Where(c => c.Name2.StartsWith("MD_FL" + leg + "_Leg-")).ToArray();
                Require(branch.Count(c => c.GetPathName() == headPath && c.ReferencedConfiguration == "Captured") == 1, "Wrong foot on leg " + leg);
                string cable = cfg == "Neutral" ? "neutral" : leg % 2 == 1 ? "plus120" : "minus120";
                Require(branch.Count(c => Label(c) == "MD_pitch_bus_flex_" + cable) == 1, "Wrong pitch cable on leg " + leg);
                Require(branch.Count(c => Label(c) == "MD_lower_tube") == 1 && !branch.Any(c => Label(c) == "datum_foot"), "Wrong lower tube or datum foot");
            }
            int original = Interferences(robot, true);
            Require(original == (cfg == "Neutral" ? 148 : 152), "Legacy interference count " + original);
            Console.WriteLine("Robot {0}, {1} active solids, zero new interferences, legacy {2}", cfg, parts.Length, original);
        }
    }
    [STAThread]
    private static int Main(string[] args)
    {
        IModelDoc2 active = null;
        try {
            product = Path.GetFullPath(args[0]).TrimEnd(Path.DirectorySeparatorChar);
            headPath = Path.Combine(product, "MD_Common_Head.SLDASM");
            robotPath = Path.Combine(product, "MD_FourLeg.SLDASM");
            var states = File.ReadAllLines(args[1]).Select(line => line.Split('\t')).ToDictionary(x => x[0], x => x.Skip(1).Select(v => double.Parse(v, CultureInfo.InvariantCulture)).ToArray());
            try { app = (ISldWorks)Marshal.GetActiveObject("SldWorks.Application"); }
            catch (COMException) { app = (ISldWorks)Activator.CreateInstance(Type.GetTypeFromProgID("SldWorks.Application", true)); app.Visible = true; }
            active = app.ActiveDoc as IModelDoc2;
            foreach (var doc in Objects(app.GetDocuments()).Cast<IModelDoc2>()) {
                var path = doc.GetPathName();
                if (String.IsNullOrEmpty(path)) continue;
                originalConfigs[path] = doc.ConfigurationManager.ActiveConfiguration.Name;
                if (path.StartsWith(product + Path.DirectorySeparatorChar, StringComparison.OrdinalIgnoreCase))
                    Require(!doc.GetSaveFlag(), "Open product document has unsaved edits. Save or close it before verifying " + path);
            }
            CheckHead(states);
            CheckPair(states.ToDictionary(item => item.Key, item => item.Value[0]));
            CheckRobot();
            return 0;
        } catch (Exception failure) {
            Console.Error.WriteLine(failure.Message);
            return 1;
        } finally {
            if (app != null) {
                foreach (var doc in Enumerable.Reverse(opened)) app.CloseDoc(doc.GetTitle());
                foreach (var doc in Objects(app.GetDocuments()).Cast<IModelDoc2>()) {
                    string cfg;
                    if (originalConfigs.TryGetValue(doc.GetPathName(), out cfg) && doc.ConfigurationManager.ActiveConfiguration.Name != cfg)
                        doc.ShowConfiguration2(cfg);
                }
                if (active != null) { int e = 0; app.ActivateDoc3(active.GetTitle(), false, 0, ref e); }
            }
        }
    }
}

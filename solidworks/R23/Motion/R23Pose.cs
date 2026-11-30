using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using SolidWorks.Interop.sldworks;

public static class R23Pose
{
    // SOLIDWORKS MathTransform uses row vectors, translation in metres.
    // Group origins share the Pitch centre at z = 20.60 mm in the bench frame.
    private static double[] Transform(double yaw, double pitch)
    {
        double z = yaw * Math.PI / 180, y = pitch * Math.PI / 180;
        double c = Math.Cos(z), s = Math.Sin(z), u = Math.Cos(y), v = Math.Sin(y);
        return new[] { c*u, s*u, -v, -s, c, 0, c*v, s*v, u, 0, 0, .0206, 1, 0, 0, 0 };
    }

    private static double[] AboutInputShaft(double[] t, double x, double y, double z)
    {
        t[9]  += x - (x*t[0] + y*t[3] + z*t[6]);
        t[10] += y - (x*t[1] + y*t[4] + z*t[7]);
        t[11] += z - (x*t[2] + y*t[5] + z*t[8]);
        return t;
    }

    public static string Apply(object application, string file, double yaw, double pitch)
    {
        var sw = (ISldWorks)application;
        int errors = 0, warnings = 0;
        var doc = (IModelDoc2)sw.OpenDoc6(file, 2, 1, "", ref errors, ref warnings);
        if (doc == null || errors != 0)
            throw new IOException("Cannot open motion assembly: " + errors);

        sw.ActivateDoc3(doc.GetTitle(), false, 0, ref errors);
        var assembly = (IAssemblyDoc)doc;
        var groups = ((object[])assembly.GetComponents(true)).Cast<IComponent2>()
            .ToDictionary(c => Path.GetFileNameWithoutExtension(c.GetPathName()));
        var utility = (IMathUtility)sw.GetMathUtility();
        var poses = new Dictionary<string, double[]> {
            { "R23_Yaw", Transform(yaw, 0) },
            { "R23_Pitch", Transform(yaw, pitch) },
            { "R23_YawInput", AboutInputShaft(Transform(-5*yaw, 0), .0084, .014549226783579, 0) },
            { "R23_PitchInput", AboutInputShaft(Transform(yaw, -pitch), 0, 0, .009) }
        };

        var limit = (IFeature)assembly.FeatureByName("Pitch_limit_120deg");
        var dimension = ((IDisplayDimension)limit.GetFirstDisplayDimension()).GetDimension2(0);
        // Chord between two points 20 mm from the hinge: 2r sin(|angle| / 2).
        dimension.SystemValue = .040 * Math.Sin(Math.Abs(pitch) * Math.PI / 360);
        foreach (var pair in poses)
            groups[pair.Key].Transform2 = (MathTransform)utility.CreateTransform(pair.Value);

        if (!doc.ForceRebuild3(false))
            throw new InvalidOperationException("Assembly rebuild failed");
        foreach (var pair in poses)
        {
            var actual = (double[])groups[pair.Key].Transform2.ArrayData;
            if (actual.Zip(pair.Value, (a, b) => Math.Abs(a-b)).Max() > 1e-7)
                throw new InvalidOperationException("Solver pose mismatch: " + pair.Key);
        }
        doc.GraphicsRedraw2();
        return String.Format("Verified output angles: Yaw {0} deg, Pitch {1} deg", yaw, pitch);
    }
    public class PairResult
    {
        public string Check { get; set; }
        public string PartA { get; set; }
        public string PartB { get; set; }
        public double Value { get; set; }
    }

    public static PairResult[] Measure(object application, string file)
    {
        var sw = (ISldWorks)application;
        var doc = (IModelDoc2)sw.GetOpenDocumentByName(file);
        var assembly = (IAssemblyDoc)doc;
        var leaves = ((object[])assembly.GetComponents(false)).Cast<IComponent2>()
            .Where(c => String.Equals(Path.GetExtension(c.GetPathName()), ".SLDPRT",
                                      StringComparison.OrdinalIgnoreCase))
            .ToDictionary(c => Path.GetFileNameWithoutExtension(c.GetPathName()));
        var results = new List<PairResult>();
        var inspection = assembly.InterferenceDetectionManager;
        try
        {
            inspection.TreatSubAssembliesAsComponents = false;
            inspection.TreatCoincidenceAsInterference = false;
            inspection.IgnoreHiddenBodies = false;
            var overlaps = (object[])inspection.GetInterferences() ?? new object[0];
            foreach (IInterference hit in overlaps)
            {
                var names = ((object[])hit.Components).Cast<IComponent2>()
                    .Select(c => Path.GetFileNameWithoutExtension(c.GetPathName()))
                    .OrderBy(n => n, StringComparer.Ordinal).ToArray();
                results.Add(new PairResult { Check = "overlap_mm3", PartA = names[0],
                    PartB = names[1], Value = hit.Volume * 1e9 });
            }
        }
        finally { inspection.Done(); }

        string[,] pairs = {
            { "datum_foot", "base" }, { "pitch_fork", "cradle_outer" },
            { "diametric_ring", "sensor_qfn" }, { "pitch_yoke", "motor_face_plate" },
            { "rotor_wire_envelope", "fixed_carrier" }, { "datum_foot", "wire_clip_stand" },
            { "pitch_fork", "motor_face_plate" }, { "lower_tube", "yaw_motor" },
            { "datum_foot", "yaw_motor" }, { "lower_tube", "cradle_outer" },
            { "rotor_wire_envelope", "stator_wire_envelope" }, { "datum_foot", "reader_bracket" }
        };
        for (int i = 0; i < pairs.GetLength(0); ++i)
        {
            string a = pairs[i, 0], b = pairs[i, 1];
            object firstPoint, secondPoint;
            double distance = doc.ClosestDistance(leaves[a], leaves[b], out firstPoint, out secondPoint);
            if (distance < 0) throw new InvalidOperationException("Distance failed: " + a + ", " + b);
            results.Add(new PairResult { Check = "distance_mm", PartA = a, PartB = b,
                                         Value = distance * 1000 });
        }
        return results.ToArray();
    }
}

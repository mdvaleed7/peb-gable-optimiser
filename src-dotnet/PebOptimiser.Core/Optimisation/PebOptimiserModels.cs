using PebOptimiser.Core.Model;

namespace PebOptimiser.Core.Optimisation;

/// <summary>
/// Standard welded I-section plate catalogue (mm) matching optimiser.py CAT.
/// </summary>
public static class PebCatalogue
{
    public static readonly int[] D = Enumerable.Range(0, 53).Select(i => 200 + 25 * i).ToArray(); // 200..1500 step 25
    public static readonly int[] Tw = { 4, 5, 6, 8, 10, 12, 14, 16 };
    public static readonly int[] Bf = Enumerable.Range(0, 14).Select(i => 125 + 25 * i).ToArray(); // 125..450 step 25
    public static readonly int[] Tf = { 5, 6, 8, 10, 12, 14, 16, 18, 20, 22, 25, 28, 32 };
    public static readonly double[] StiffenerT = { 0.006, 0.008, 0.010, 0.012, 0.016 };

    public static int[] ForKey(string key) => key switch
    {
        "D" => D,
        "tw" => Tw,
        "bf" => Bf,
        "tf" => Tf,
        _ => throw new ArgumentException($"Unknown catalogue key '{key}'.")
    };

    public static int NearestIndex(int[] cat, double value)
    {
        int bestIdx = 0;
        double bestErr = double.PositiveInfinity;
        for (int i = 0; i < cat.Length; i++)
        {
            double err = Math.Abs(cat[i] - value);
            if (err < bestErr) { bestErr = err; bestIdx = i; }
        }
        return bestIdx;
    }
}

public sealed class TemplateDesign
{
    public double[] Knots { get; set; } = Array.Empty<double>();
    public int[] D { get; set; } = Array.Empty<int>();             // mm at each knot
    public int[][] Plates { get; set; } = Array.Empty<int[]>();    // [tw, bf, tf] mm per segment

    public TemplateDesign Clone() => new()
    {
        Knots = (double[])Knots.Clone(),
        D = (int[])D.Clone(),
        Plates = Plates.Select(p => (int[])p.Clone()).ToArray()
    };

    public MemberProfile ToProfile() => new(
        Knots.Zip(D, (s, d) => new ProfileKnot(s, d / 1000.0)).ToList(),
        Plates.Select(p => new Plates(p[0] / 1000.0, p[1] / 1000.0, p[2] / 1000.0)).ToList());
}

public sealed class PebDesign
{
    public Dictionary<string, TemplateDesign> Templates { get; set; } = new(StringComparer.Ordinal);

    public PebDesign Clone() => new()
    {
        Templates = Templates.ToDictionary(kv => kv.Key, kv => kv.Value.Clone(), StringComparer.Ordinal)
    };
}

public sealed class WindSpec
{
    public double Vb { get; set; } = 44.0;
    public double K1 { get; set; } = 1.0;
    public double K2 { get; set; } = 1.0;
    public double K3 { get; set; } = 1.0;
    public double K4 { get; set; } = 1.0;
    public double Kd { get; set; } = 0.9;
    public double Ka { get; set; } = 0.8;
    public double Kc { get; set; } = 0.9;
    public double[] Cpi { get; set; } = { 0.2, -0.2 };
    public bool CpeVerified { get; set; } = false;
    public string? VerifiedMultiSpanInputs { get; set; }
    public List<GableCpeCase> Cases { get; set; } = new();
}

public sealed class PebOptimiserOptions
{
    public bool SlenderWeb { get; set; } = false;
    public bool Stiffeners { get; set; } = false;
    public double StiffenerPenaltyKg { get; set; } = 0.0;
    public bool ConstantBf { get; set; } = true;
    public bool RafterSixSections { get; set; } = true;
    public bool ScreenCombos { get; set; } = true;
}

public sealed class PebLimits
{
    public double DcTarget { get; set; } = 1.0;
    public double RafterDefl { get; set; } = 180.0;
    public double EaveDrift { get; set; } = 150.0;
    public double CraneDrift { get; set; } = 200.0;
    public double RailSpreadMm { get; set; } = 10.0;
    public double TaperMaxMmPerM { get; set; } = 150.0;
    public double TimeLimitMin { get; set; } = 60.0;
}

public sealed class PebOptimiserInput
{
    public string DesignCode { get; set; } = "2007";
    public string Name { get; set; } = "PEB_2S";
    public double[] Spans { get; set; } = { 24.0, 24.0 };
    public double EaveHeight { get; set; } = 8.0;
    public double Slope { get; set; } = 0.1;
    public string Roof { get; set; } = "multigable";
    public double Bay { get; set; } = 7.5;
    public double PurlinSpacing { get; set; } = 1.5;
    public double GirtSpacing { get; set; } = 1.5;
    public string InteriorColumns { get; set; } = "leaning";
    public string BaseExt { get; set; } = "PINNED";
    public string BaseInt { get; set; } = "PINNED";
    public int BucklingMaxSteps { get; set; } = 15;
    public double FyMpa { get; set; } = 345.0;
    public double FuMpa { get; set; } = 490.0;
    public double QSdlSlope { get; set; } = 0.15;
    public double QCollPlan { get; set; } = 0.10;
    public double QLlPlan { get; set; } = 0.75;
    public double QWall { get; set; } = 0.10;
    public double SwFactor { get; set; } = 1.0;
    public int FlyEvery { get; set; } = 2;
    public double PurlinB1Mm { get; set; } = 20.0;
    public double PurlinWebKl { get; set; } = 1.0;
    public WindSpec Wind { get; set; } = new();
    public List<CraneSpec> Cranes { get; set; } = new();
    public PebOptimiserOptions Options { get; set; } = new();
    public PebLimits Limits { get; set; } = new();
    public PebDesign Seed { get; set; } = new();

    // Match the external coefficient review to the inputs used for the sizing run.
    public string MultiSpanWindBasis() => FormattableString.Invariant(
        $"{Roof}|{EaveHeight:R}|{Slope:R}|{Bay:R}|{string.Join(",", Spans.Select(x => x.ToString("R", System.Globalization.CultureInfo.InvariantCulture)))}");

    public void Validate()
    {
        if (BucklingMaxSteps is < 1 or > 100)
            throw new ArgumentException("BucklingMaxSteps must be in [1, 100].");
        if (DesignCode is not ("2007" or "2026"))
            throw new ArgumentException("DesignCode must be '2007' or '2026'.");
        if (DesignCode == "2026")
            throw new ArgumentException("IS 800:2026 resistance is not implemented and independently verified. Sizing is blocked rather than running IS 800:2007 in its place.");
        if (!Wind.CpeVerified || Wind.Cases.Count == 0 || Wind.Cpi.Length == 0 ||
            Wind.Cpi.Any(c => !double.IsFinite(c)) ||
            Wind.Cases.Any(c => c.Walls.Length != 2 || c.Roof.Length == 0 ||
                c.Walls.Any(x => !double.IsFinite(x)) || c.Roof.Any(x => !double.IsFinite(x))))
            throw new ArgumentException("Sizing requires reviewed, finite wind coefficients; demo, missing and invalid coefficients are blocked.");
        if (Spans.Length > 1 && Wind.VerifiedMultiSpanInputs != MultiSpanWindBasis())
            throw new ArgumentException("Multi-span wind coefficients must be reviewed for this exact portal geometry; stale or unverified coefficients are blocked.");
        if (!double.IsFinite(FyMpa) || FyMpa <= 0 || !double.IsFinite(FuMpa) || FuMpa < FyMpa)
            throw new ArgumentException("Steel strengths must be finite with FuMpa >= FyMpa > 0.");
        if (!(Limits.DcTarget > 0 && Limits.DcTarget <= 1.0))
            throw new ArgumentException("DcTarget must be in (0, 1].");
        if (Limits.RafterDefl <= 0 || Limits.EaveDrift <= 0 || Limits.CraneDrift <= 0 || Limits.RailSpreadMm <= 0)
            throw new ArgumentException("Serviceability limits must be positive.");
    }

    public FrameInput BuildFrameInput(PebDesign design)
    {
        var (pd, _, _) = Is875WindCpe.DesignWindPressure(
            Wind.Vb, Wind.K1, Wind.K2, Wind.K3, Wind.K4, Wind.Kd, Wind.Ka, Wind.Kc);
        var windCases = new List<WindCase>();
        foreach (var wc in Wind.Cases)
            foreach (double cpi in Wind.Cpi)
                windCases.Add(new WindCase($"{wc.Label} CPI{cpi:+0.0;-0.0}", cpi, wc.Walls[0], wc.Walls[1], wc.Roof));

        MemberProfile? GetProf(string key) => design.Templates.TryGetValue(key, out var t) ? t.ToProfile() : null;

        return new FrameInput
        {
            DesignCode = DesignCode,
            BucklingMaxSteps = BucklingMaxSteps,
            Name = Name,
            Spans = (double[])Spans.Clone(),
            EaveHeight = EaveHeight,
            Slope = Slope,
            Roof = Roof,
            Bay = Bay,
            PurlinSpacing = PurlinSpacing,
            GirtSpacing = GirtSpacing,
            BaseExt = BaseExt,
            BaseInt = BaseInt,
            InteriorColumns = InteriorColumns,
            FyMpa = FyMpa,
            FuMpa = FuMpa,
            RafterSrExt = GetProf("raf_ext"),
            RafterSrInt = GetProf("raf_int"),
            RafterSs = GetProf("raf_ss"),
            ColExt = GetProf("col_ext"),
            ColInt = GetProf("col_int"),
            Bracket = GetProf("bracket"),
            Cranes = Cranes.ToList(),
            Loads = new FrameLoads
            {
                QSdlSlope = QSdlSlope,
                QCollPlan = QCollPlan,
                QLlPlan = QLlPlan,
                QWall = QWall,
                SwFactor = SwFactor,
                PdWind = pd,
                WindCases = windCases,
                CpeVerified = Wind.CpeVerified
            }
        };
    }

    public static PebOptimiserInput CreateDefaultTwoSpanDemo()
    {
        return new PebOptimiserInput
        {
            Name = "PEB_2S",
            Spans = new[] { 24.0, 24.0 },
            EaveHeight = 8.0,
            Slope = 0.1,
            Roof = "multigable",
            Bay = 7.5,
            Wind = new WindSpec
            {
                Cases = new List<GableCpeCase>
                {
                    new("+X", new[] { 0.7, -0.3 }, new[] { -0.9, -0.5, -0.4, -0.3 }),
                    new("-X", new[] { -0.3, 0.7 }, new[] { -0.3, -0.4, -0.5, -0.9 }),
                    new("LONG", new[] { -0.6, -0.6 }, new[] { -0.8, -0.8, -0.8, -0.8 }),
                }
            },
            Seed = new PebDesign
            {
                Templates = new Dictionary<string, TemplateDesign>
                {
                    ["raf_ext"] = new() { Knots = new[] { 0, 0.1, 0.2, 0.35, 0.55, 0.75, 1.0 }, D = new[] { 800, 700, 600, 450, 450, 500, 550 }, Plates = new[] { new[] { 6, 200, 12 }, new[] { 6, 200, 12 }, new[] { 5, 200, 8 }, new[] { 5, 200, 8 }, new[] { 5, 200, 8 }, new[] { 5, 200, 8 } } },
                    ["raf_int"] = new() { Knots = new[] { 0, 0.1, 0.2, 0.35, 0.55, 0.75, 1.0 }, D = new[] { 900, 750, 600, 450, 450, 500, 550 }, Plates = new[] { new[] { 6, 200, 12 }, new[] { 6, 200, 12 }, new[] { 5, 200, 8 }, new[] { 5, 200, 8 }, new[] { 5, 200, 8 }, new[] { 5, 200, 8 } } },
                    ["raf_ss"]  = new() { Knots = new[] { 0, 0.5, 1.0 }, D = new[] { 800, 450, 800 }, Plates = new[] { new[] { 6, 200, 12 }, new[] { 6, 200, 12 } } },
                    ["col_ext"] = new() { Knots = new[] { 0, 1.0 }, D = new[] { 300, 800 }, Plates = new[] { new[] { 6, 225, 12 } } },
                    ["col_int"] = new() { Knots = new[] { 0, 1.0 }, D = new[] { 250, 250 }, Plates = new[] { new[] { 6, 200, 10 } } },
                    ["bracket"] = new() { Knots = new[] { 0, 1.0 }, D = new[] { 450, 300 }, Plates = new[] { new[] { 6, 200, 12 } } },
                }
            }
        };
    }

    public static PebOptimiserInput CreateSingleSpanPortal(double spanM = 20.0, double lengthM = 40.0, double eaveM = 7.0, double slope = 0.1)
    {
        return new PebOptimiserInput
        {
            Name = $"PEB_1S_{spanM:0}m",
            Spans = new[] { spanM },
            EaveHeight = eaveM,
            Slope = slope,
            Roof = "multigable",
            Bay = 7.5,
            Wind = new WindSpec
            {
                CpeVerified = true,
                Cases = Is875WindCpe.SingleSpanGableCpe(spanM, lengthM, eaveM, slope)
            },
            Seed = new PebDesign
            {
                Templates = new Dictionary<string, TemplateDesign>
                {
                    ["raf_ext"] = spanM >= 16.0
                        ? new() { Knots = new[] { 0.0, 0.15, 0.30, 0.45, 0.60, 0.80, 1.0 }, D = new[] { 750, 650, 550, 400, 400, 450, 500 }, Plates = new[] { new[] { 6, 200, 12 }, new[] { 6, 200, 12 }, new[] { 5, 200, 8 }, new[] { 5, 200, 8 }, new[] { 5, 200, 8 }, new[] { 5, 200, 8 } } }
                        : new() { Knots = new[] { 0.0, 0.5, 1.0 }, D = new[] { 600, 400, 450 }, Plates = new[] { new[] { 6, 175, 10 }, new[] { 5, 175, 8 } } },
                    ["col_ext"] = new() { Knots = new[] { 0.0, 1.0 }, D = new[] { 300, 750 }, Plates = new[] { new[] { 6, 225, 12 } } },
                }
            }
        };
    }
}

namespace PebOptimiser.Core.Model;

public static class SteelConstants
{
    public const double RhoSteel = 7850.0;                           // kg/m^3
    public const double GammaSteel = RhoSteel * 9.80665 / 1000.0;    // kN/m^3 (76.9822)
    public const double ESteel = Is800Engine.ESteel;                 // 200e6 kN/m^2
    public const double Poisson = Is800Engine.Poisson;               // 0.30
    public const double AlphaT = 12e-6;                              // /degC
    public const double Tol = 1e-9;
    public const double NotionalFraction = 0.005;                    // IS 800 Cl. 4.3.6 (0.5%)
}

public sealed record ProfileKnot(double SFrac, double DepthM);

public sealed record MemberProfile(IReadOnlyList<ProfileKnot> Knots, IReadOnlyList<Plates> SegmentPlates)
{
    public void Validate(string name)
    {
        if (Knots.Count < 2 || SegmentPlates.Count != Knots.Count - 1)
            throw new ArgumentException($"{name}: need >= 2 knots and SegmentPlates.Count == Knots.Count - 1.");
        if (Math.Abs(Knots[0].SFrac) > SteelConstants.Tol || Math.Abs(Knots[^1].SFrac - 1.0) > SteelConstants.Tol)
            throw new ArgumentException($"{name}: knot positions must run from 0 to 1.");
        for (int i = 0; i < Knots.Count - 1; i++)
        {
            if (Knots[i + 1].SFrac <= Knots[i].SFrac)
                throw new ArgumentException($"{name}: knot positions must be strictly increasing.");
        }
        foreach (var k in Knots)
            if (k.DepthM <= 0) throw new ArgumentException($"{name}: knot depth must be > 0.");
        foreach (var p in SegmentPlates)
            if (Math.Min(p.Tw, Math.Min(Math.Min(p.BfIn, p.TfIn), Math.Min(p.BfOut, p.TfOut))) <= 0)
                throw new ArgumentException($"{name}: all plate dimensions must be > 0.");
    }

    public MemberProfile Mirror()
    {
        var knots = new List<ProfileKnot>(Knots.Count);
        for (int i = Knots.Count - 1; i >= 0; i--)
            knots.Add(new ProfileKnot(1.0 - Knots[i].SFrac, Knots[i].DepthM));
        var plates = new List<Plates>(SegmentPlates.Count);
        for (int i = SegmentPlates.Count - 1; i >= 0; i--)
            plates.Add(SegmentPlates[i]);
        return new MemberProfile(knots, plates);
    }
}

public sealed record WindCase(string Title, double Cpi, double CpeWallLeft, double CpeWallRight, IReadOnlyList<double> CpeRoof);

public sealed class FrameLoads
{
    public double QSdlSlope { get; init; } = 0.15;
    public double QCollPlan { get; init; } = 0.10;
    public double QLlPlan { get; init; } = 0.75;
    public double QWall { get; init; } = 0.10;
    public double SwFactor { get; init; } = 1.0;
    public double PdWind { get; init; } = 0.0;
    public List<WindCase> WindCases { get; init; } = new();
    public bool CpeVerified { get; init; } = false;
}

public sealed record CraneSpec(
    int SpanIndex,
    double BracketLevel,
    double E,
    double CapacityKn,
    double BridgeKn,
    double CrabKn,
    double AMin,
    double WheelBase,
    int WheelsPerRail = 2,
    double GantryKnPerM = 0.0,
    double GantryDepth = 0.0,
    double Impact = 0.25,
    double Surge = 0.05)
{
    public CraneReactions ComputeReactions(double span, double bay)
    {
        double lc = span - 2.0 * E;
        if (WheelsPerRail < 1 || !(bay > 0 && WheelBase > 0))
            throw new ArgumentException("Positive integer wheel count, wheel pitch and bay required.");
        double lift = CrabKn + CapacityKn;
        if (!(AMin > 0 && AMin < lc / 2.0))
            throw new ArgumentException($"Crane a_min {AMin} m must be between 0 and half the rail gauge {lc / 2.0:F2} m.");
        double pMax = BridgeKn / (2.0 * WheelsPerRail) + lift * (lc - AMin) / lc / WheelsPerRail;
        double pMin = BridgeKn / (2.0 * WheelsPerRail) + lift * AMin / lc / WheelsPerRail;
        double il = 0.0;
        int midIdx = WheelsPerRail / 2;
        for (int i = 0; i < WheelsPerRail; i++)
            il += Math.Max(0.0, 1.0 - Math.Abs(i - midIdx) * WheelBase / bay);
        return new CraneReactions(lc, pMax, pMin, il, pMax * (1.0 + Impact) * il, pMin * il, Surge * lift / WheelsPerRail * il, GantryKnPerM * bay);
    }
}

public readonly record struct CraneReactions(double Lc, double PMax, double PMin, double InfluenceSum, double RMax, double RMin, double H, double G);

public sealed class FrameInput
{
    public required string Name { get; init; }
    public required double[] Spans { get; init; }
    public double EaveHeight { get; init; } = 8.0;
    public double Slope { get; init; } = 0.1;
    public string Roof { get; init; } = "multigable";   // "multigable" | "single_ridge"
    public double Bay { get; init; } = 7.5;
    public double PurlinSpacing { get; init; } = 1.5;
    public int StationsPerPurlin { get; init; } = 1;
    public double GirtSpacing { get; init; } = 1.5;
    public int InteriorColSubdiv { get; init; } = 4;
    public string BaseExt { get; init; } = "PINNED";    // "PINNED" | "FIXED"
    public string BaseInt { get; init; } = "PINNED";
    public string InteriorColumns { get; init; } = "leaning"; // "leaning" | "rigid"
    public double FyMpa { get; init; } = 345.0;
    public double FuMpa { get; init; } = 490.0;
    public bool BucklingEigen { get; init; } = false;
    public int BucklingMaxSteps { get; init; } = 15;
    public MemberProfile? RafterSrExt { get; init; }
    public MemberProfile? RafterSrInt { get; init; }
    public MemberProfile? RafterSs { get; init; }
    public Dictionary<int, MemberProfile> RafterOverrides { get; init; } = new();
    public MemberProfile? ColExt { get; init; }
    public MemberProfile? ColInt { get; init; }
    public MemberProfile? Bracket { get; init; }
    public List<CraneSpec> Cranes { get; init; } = new();
    public FrameLoads Loads { get; init; } = new();
    public string DesignCode { get; init; } = "2007";   // "2007" | "2026"
}

public sealed record LoadRule(string Tag, double D, double C, double L, double W, double Cl = 0.0, bool Notional = false, string? LlMode = null);

public sealed record LoadItem(bool IsMember, int TargetId, string Direction, double WOrFx, double Fy = 0.0, double Mz = 0.0);

public sealed record LoadCaseDef(int Lc, string Title, string? LoadType, List<LoadItem> Items, bool SelfWeight, string Group);

public sealed record LoadCombo(int Lc, string Title, List<(int Lc, double Factor)> Pairs, bool GravityOnly);

public sealed record RoofPiece(int Index, double X0, double X1, double Y0, double Y1, int Span, string Kind, bool IntA, bool IntB);

public sealed record LineStation(int J, int NodeId, double X, double Y, double S, double SFrac, double DepthM, bool IsPurlin);

public sealed record SnappedKnot(int J, double S, double SFrac, double DepthM);

public sealed record FrameMember(
    int Id, int LineIndex, string LineName, int J, int SegIndex,
    int NodeA, int NodeB, int StartNode, int EndNode, bool Reversed,
    double Length, double Da, double Db, double F1, double F3,
    Plates Plates, bool TopIsOuter, int SignIc,
    double XHatX, double XHatY, double YHatX, double YHatY, double Zz,
    bool PurlinA, bool PurlinB);

public sealed class MemberLine
{
    public required int Index { get; init; }
    public required string Name { get; init; }
    public required string Type { get; init; }   // "col", "raf", "brk"
    public required string Kind { get; init; }   // "ext_L", "ext_R", "int", "S-R", "R-S", "S-S", "brk"
    public int? Span { get; init; }
    public double Length { get; init; }
    public int NSub { get; init; }
    public (double X, double Y) OuterNormal { get; init; }
    public List<LineStation> Stations { get; init; } = new();
    public List<SnappedKnot> Knots { get; init; } = new();
    public List<Plates> Plates { get; init; } = new();
    public List<int> MemberIds { get; init; } = new();
}

public sealed record CraneRuntimeInfo(int CraneIndex, int Span, CraneReactions Reactions, double RailHeight, (int Left, int Right) Tips, (int Left, int Right) Roots, double GantryDepth);

public sealed record VirtualCaseInfo(string Kind, int ColumnLine, int Span, int NodeId, int[] SupportNodes);

public readonly record struct StationEndAction(int StationJ, double NComp, double VLocal, double MIc);

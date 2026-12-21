using PebOptimiser.Core;
using Xunit;

namespace PebOptimiser.Tests;

public class PebOptimiserParityTests
{
    private static void AssertRelClose(double actual, double expected, double relTol = 1e-6)
    {
        double err = Math.Abs(actual - expected) / Math.Max(1.0, Math.Abs(expected));
        Assert.True(err <= relTol, $"Expected {expected:G10}, got {actual:G10} (rel err {err:E3} > {relTol:E3})");
    }

    [Fact]
    public void BandedSpdSolver_Exact_Tridiagonal_And_MatVec()
    {
        int n = 120;
        var solver = new BandedSpdSolver(n, 2);
        var ab = solver.AllocateBand();
        var xTrue = new double[n];
        for (int i = 0; i < n; i++)
        {
            xTrue[i] = Math.Sin(0.1 * (i + 1));
            solver.AddUpper(ab, i, i, 10.0);
            if (i + 1 < n) solver.AddUpper(ab, i, i + 1, -2.0);
            if (i + 2 < n) solver.AddUpper(ab, i, i + 2, 0.5);
        }
        var b = new double[n];
        solver.MatVec(ab, xTrue, b);

        var factor = (double[])ab.Clone();
        Assert.True(solver.FactorInPlace(factor));
        solver.SolveInPlace(factor, b);

        double maxErr = 0.0;
        for (int i = 0; i < n; i++) maxErr = Math.Max(maxErr, Math.Abs(b[i] - xTrue[i]));
        Assert.True(maxErr < 1e-12, $"Max error {maxErr} exceeded 1e-12");
    }

    [Fact]
    public void SectionProperties_Match_TestIs800_2026_ClosedForm()
    {
        // Matches test_is800_2026.py: d=400, w=10, b=200, t=12 -> D=424 mm
        var p = new Plates(0.010, 0.200, 0.012);
        var s = Is800Engine.ComputeISection(0.424, p);
        AssertRelClose(s.Iz * 1e12, 257083733.333333, 1e-10);
        AssertRelClose(s.Iy * 1e12, 16033333.333333, 1e-10);
        AssertRelClose(s.Zp * 1e9, 1388800.0, 1e-10);

        var cap = Is800Engine.ComputeCapacities2007(0.424, p, 250.0, 3.0, 3.0, 3.0, 3.0);
        AssertRelClose(cap.Vd, 524.863881081478, 1e-10);
        AssertRelClose(cap.McrIn, 788.7039696785, 1e-9);
    }

    [Fact]
    public void Is800_Table8_And_Cl9322_Kz_Floor_And_Klt_NonNegative()
    {
        // IS 800:2007 Table 9(b)/9(c) (IS 800:2026 Table 8(C)/8(D)): KL/r = 80, fy = 250 MPa -> b(0.34)=0.661, c(0.49)=0.600
        double lam = 80.0 * Math.Sqrt(250.0 / 200000.0) / Math.PI;
        Assert.Equal(0.661, Math.Round(Is800Engine.Chi(lam, Is800Engine.AlphaB), 3));
        Assert.Equal(0.600, Math.Round(Is800Engine.Chi(lam, Is800Engine.AlphaC), 3));

        // lamZ = 0.1 < 0.2 -> Kz must floor at 1.0 (never < 1.0!)
        var (by, bz) = Is800Engine.MemberInteraction9322(
            ny: 0.5, nz: 0.5, lamZ: 0.1, lamLt: 1.0, mzRatio: 0.5, cmz: 1.0);
        Assert.True(bz >= 0.5 + 0.5 - 1e-12, $"Kz floor violated: bz={bz}");
        // Extreme ny -> KLT must clamp >= 0 (never negative!)
        var (byHigh, _) = Is800Engine.MemberInteraction9322(
            ny: 10.0, nz: 0.5, lamZ: 0.5, lamLt: 1.0, mzRatio: 1.0, cmz: 1.0);
        Assert.True(byHigh >= 10.0 - 1e-12, $"KLT went negative: byHigh={byHigh}");
    }

    [Fact]
    public void TaperBuckling_Prismatic_And_FlexibleWeb_Match_ClosedForm()
    {
        // Matches test_is800_2026.py lines 110-135
        var rigid = TaperBuckling.ComputeCritical(
            new[] { new TaperSegment(3.0, 0.424, 0.424, 0.010, 0.200, 0.012) },
            cells: 12, E: 200e6, centrePoint: false, flexible: false);
        AssertRelClose(rigid.Pcry, 3516.503494, 1e-5);
        AssertRelClose(rigid.Pcrz, 56384.7721323, 1e-5);
        AssertRelClose(rigid.PcrT, 5699.6847164, 1e-5);
        AssertRelClose(rigid.Mcr, 788.7039696785, 1e-5);

        // Single sine wave flexible-web independent benchmarks
        var flex1 = TaperBuckling.ComputeCritical(
            new[] { new TaperSegment(3.0, 0.424, 0.424, 0.010, 0.200, 0.012) },
            cells: 12, E: 200e6, centrePoint: false, flexible: true);
        AssertRelClose(flex1.PcrT, 5679.7303305, 1e-5);
        AssertRelClose(flex1.Mcr, 787.32214744, 1e-5);

        var flex2 = TaperBuckling.ComputeCritical(
            new[] { new TaperSegment(3.0, 0.700, 0.700, 0.004, 0.200, 0.010) },
            cells: 12, E: 200e6, centrePoint: false, flexible: true);
        AssertRelClose(flex2.PcrT, 4023.69659845, 1e-5);
        AssertRelClose(flex2.Mcr, 1020.22491358, 1e-5);

        var flex3 = TaperBuckling.ComputeCritical(
            new[] { new TaperSegment(1.5, 0.700, 0.700, 0.004, 0.200, 0.010) },
            cells: 12, E: 200e6, centrePoint: false, flexible: true);
        AssertRelClose(flex3.PcrT, 15794.03110594, 1e-5);
        AssertRelClose(flex3.Mcr, 4042.59097299, 1e-5);
    }

    [Theory]
    [InlineData(6.0, 0.24, 100.74)]
    [InlineData(6.0, 0.36, 112.31)]
    [InlineData(6.0, 0.48, 126.73)]
    [InlineData(6.0, 0.60, 141.27)]
    [InlineData(9.0, 0.24, 43.78)]
    [InlineData(9.0, 0.36, 46.58)]
    [InlineData(9.0, 0.48, 50.42)]
    [InlineData(9.0, 0.60, 54.78)]
    [InlineData(12.0, 0.24, 24.18)]
    [InlineData(12.0, 0.36, 25.32)]
    [InlineData(12.0, 0.48, 26.87)]
    [InlineData(12.0, 0.60, 28.67)]
    public void TaperBuckling_Matches_All_12_Andrade2007_Benchmarks(double spanM, double hM, double andradeLoadKn)
    {
        // Andrade et al. (2007), Fig 3e and Table 5 — exact geometry from test_is800_2026.py lines 138-156
        double endD = hM + 0.0127;
        double midD = 0.6 + 0.0127;
        var profile = new[]
        {
            new TaperSegment(spanM / 2.0, endD, midD, 0.0095, 0.15, 0.0127),
            new TaperSegment(spanM / 2.0, midD, endD, 0.0095, 0.15, 0.0127),
        };
        double targetMcr = andradeLoadKn * spanM / 4.0;
        var coarse = TaperBuckling.ComputeCritical(profile, cells: 24, E: 210e6, centrePoint: true, flexible: true);
        Assert.True(Math.Abs(coarse.Mcr / targetMcr - 1.0) < 0.02,
            $"Span={spanM}m h={hM}m: C# Mcr={coarse.Mcr:F3} vs Andrade target={targetMcr:F3} kNm");
    }
}

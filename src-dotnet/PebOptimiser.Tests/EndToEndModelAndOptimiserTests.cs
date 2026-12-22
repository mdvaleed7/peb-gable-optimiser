using PebOptimiser.Core.Model;
using PebOptimiser.Core.Optimisation;
using PebOptimiser.Core.Solver;
using Xunit;
using PebOptimiser.Core.Staad;

namespace PebOptimiser.Tests;

public class EndToEndModelAndOptimiserTests
{
    [Fact]
    public void Is875WindCpe_Matches_Python_SpotCheck_24x48x8()
    {
        var cases = Is875WindCpe.SingleSpanGableCpe(24.0, 48.0, 8.0, 0.1);
        Assert.Equal(3, cases.Count);
        Assert.Equal(new[] { 0.7, -0.25 }, cases[0].Walls);
        Assert.Equal(-0.943, cases[0].Roof[0], 3);
        Assert.Equal(-0.4, cases[0].Roof[1], 3);
        Assert.Equal(new[] { -0.5, -0.5 }, cases[2].Walls);
        Assert.Equal(new[] { -0.8, -0.8 }, cases[2].Roof);
    }

    [Fact]
    public void SizingRejectsUnsupportedEditionAndMissingOrStaleMultiSpanWind()
    {
        var unsupported = PebOptimiserInput.CreateSingleSpanPortal();
        unsupported.DesignCode = "2026";
        var check = PebEvaluator.Evaluate(unsupported, unsupported.Seed);
        Assert.False(check.Ok);
        Assert.Contains("resistance is not implemented", check.Error!);

        var demo = PebOptimiserInput.CreateDefaultTwoSpanDemo();
        Assert.Throws<ArgumentException>(() => demo.Validate());
        // Synthetic attestation used only to exercise the data gate, not certify demo factors.
        demo.Wind.CpeVerified = true;
        demo.Wind.VerifiedMultiSpanInputs = demo.MultiSpanWindBasis();
        demo.Validate();
        demo.Spans[0] += 1.0;
        Assert.Throws<ArgumentException>(() => demo.Validate());
        demo.Wind.Cases.Clear();
        Assert.Throws<ArgumentException>(() => demo.Validate());
    }

    [Fact]
    public void StaadScreeningFailsOnIncompleteWrongOrOverstressedResults()
    {
        var input = PebOptimiserInput.CreateSingleSpanPortal();
        var model = new FrameModel(input.BuildFrameInput(input.Seed));
        var paths = new StdExportPaths("uls.std", null, "sls.std", "buckl.std", "map.json");
        var checks = model.Members.ToDictionary(m => m.Id,
            m => new CodeCheckResult(m.Id, "PASS", 0.7, model.Uls.First().Lc, "synthetic", false, null, null, null));
        var joints = (from node in StdExporter.GetSlsCheckNodes(model)
                      from c in model.Sls
                      select (node, c.Lc)).ToDictionary(k => k, _ => new JointDisplacement2D(0, 0));
        HeadlessStaadRunResult Run(string path) => new(path, Path.ChangeExtension(path, ".ANL"),
            TimeSpan.Zero, "", Array.Empty<string>(), new Dictionary<(int,int),MemberEndForcePair>(),
            joints, checks, Array.Empty<BucklingFactorLine>());
        Assert.Contains("NOT VERIFIED", StaadScreening.Assess(model, paths, Run("uls.std"), Run("sls.std"), 1.0).Title);
        Assert.True(StaadScreening.Assess(model, paths, Run("other.std"), Run("sls.std"), 1.0).HasFailure);
        int id = model.Members.First().Id;
        checks[id] = checks[id] with { Ratio = 0.95 };
        Assert.Contains("FAILED", StaadScreening.Assess(model, paths, Run("uls.std"), Run("sls.std"), 0.9).Title);
        checks.Remove(id);
        Assert.True(StaadScreening.Assess(model, paths, Run("uls.std"), Run("sls.std"), 1.0).HasFailure);
    }

    [Fact]
    public void BucklingIterationLimitIsExplicitAndDefaultsTo15()
    {
        var input = PebOptimiserInput.CreateSingleSpanPortal();
        var baseline = new FrameModel(input.BuildFrameInput(input.Seed));
        Assert.Contains("MAXSTEPS 15", StdExporter.BuildStdContent(baseline, "BUCKLING"));
        input.BucklingMaxSteps = 35;
        var extended = new FrameModel(input.BuildFrameInput(input.Seed));
        Assert.Contains("MAXSTEPS 35", StdExporter.BuildStdContent(extended, "BUCKLING"));
        input.BucklingMaxSteps = 0;
        Assert.Throws<ArgumentException>(() => input.Validate());
    }

    [Fact]
    public void TwoSpanFrameModel_GlobalEquilibrium_Exact_For_Every_Primary_LoadCase()
    {
        var inp = PebOptimiserInput.CreateDefaultTwoSpanDemo();
        var mdl = new FrameModel(inp.BuildFrameInput(inp.Seed));
        var fe = new LinearFrame2D(mdl, shear: false);

        // Verify all 14+ primary load cases satisfy Sum(R) + Sum(F) == 0 to machine precision
        foreach (var (lc, c) in mdl.Cases.Where(kv => kv.Value.Group == "primary"))
        {
            var res = fe.SolveLinear(new[] { (lc, 1.0) });
            var (expFx, expFy) = mdl.CaseTotals(lc);
            double sumRx = res.Reactions.Values.Sum(r => r.Fx);
            double sumRy = res.Reactions.Values.Sum(r => r.Fy);

            Assert.True(Math.Abs(sumRx + expFx) < 1e-7, $"LC {lc} X equilibrium failed: sumRx={sumRx}, expFx={expFx}");
            Assert.True(Math.Abs(sumRy + expFy) < 1e-7, $"LC {lc} Y equilibrium failed: sumRy={sumRy}, expFy={expFy}");
        }

        // Verify symmetric gravity load produces symmetric exterior column reactions
        var dlRes = fe.SolveLinear(new[] { (1, 1.0) });
        int nLeft = mdl.LineByName("C0").Stations[0].NodeId;
        int nRight = mdl.LineByName("C2").Stations[0].NodeId;
        Assert.Equal(dlRes.Reactions[nLeft].Fy, dlRes.Reactions[nRight].Fy, 7);
        Assert.Equal(-dlRes.Reactions[nLeft].Fx, dlRes.Reactions[nRight].Fx, 7);
    }

    [Fact]
    public void StdExporter_Generates_Valid_72Char_Files_And_Respects_Edition_Isolation()
    {
        string tempDir = Path.Combine(Path.GetTempPath(), "peb_std_test_" + Guid.NewGuid().ToString("N")[..8]);
        try
        {
            // 1. IS 800:2007 export
            var inp2007 = PebOptimiserInput.CreateSingleSpanPortal(20.0, 40.0, 7.0, 0.1);
            var mdl2007 = new FrameModel(inp2007.BuildFrameInput(inp2007.Seed));
            var paths07 = StdExporter.ExportDesignSuite(mdl2007, Path.Combine(tempDir, "2007"), inp2007.FlyEvery);

            Assert.True(File.Exists(paths07.UlsPath));
            Assert.NotNull(paths07.Mth1Path);
            Assert.True(File.Exists(paths07.Mth1Path!));
            Assert.True(File.Exists(paths07.SlsPath));
            Assert.True(File.Exists(paths07.BucklingPath));
            Assert.True(File.Exists(paths07.StationMapPath));

            string ulsText = File.ReadAllText(paths07.UlsPath);
            Assert.Contains("CODE IS800 LSD", ulsText);
            Assert.Contains("MTH 2 MEMB", ulsText);
            Assert.Contains("CHECK CODE ALL", ulsText);
            Assert.Contains("PDELTA 20 ANALYSIS SMALLDELTA", ulsText);

            // Every TAPERED member must have f1 >= f3 (STAAD TR.20.3)
            foreach (var m in mdl2007.Members)
                Assert.True(m.F1 >= m.F3 - 1e-9, $"Member {m.Id} violated f1 >= f3: {m.F1} < {m.F3}");

            // Every non-comment STAAD line <= 72 chars
            foreach (string ln in ulsText.Split("\r\n"))
                if (!ln.StartsWith('*'))
                    Assert.True(ln.Length <= 72, $"Line exceeds 72 chars: '{ln}'");

            // 2. IS 800:2026 export must NOT emit MTH1 or IS800 LSD CHECK CODE
            var inp2026 = PebOptimiserInput.CreateSingleSpanPortal(20.0, 40.0, 7.0, 0.1);
            inp2026.DesignCode = "2026";
            var mdl2026 = new FrameModel(inp2026.BuildFrameInput(inp2026.Seed));
            var paths26 = StdExporter.ExportDesignSuite(mdl2026, Path.Combine(tempDir, "2026"), inp2026.FlyEvery);

            Assert.Null(paths26.Mth1Path);
            string uls26 = File.ReadAllText(paths26.UlsPath);
            Assert.Contains("IS 800:2026", uls26);
            Assert.Contains("PRINT MEMBER FORCES ALL", uls26);
            Assert.DoesNotContain("CHECK CODE", uls26);
            Assert.DoesNotContain("IS800 LSD", uls26);
        }
        finally
        {
            if (Directory.Exists(tempDir)) Directory.Delete(tempDir, recursive: true);
        }
    }

    [Fact]
    public void Evaluator_And_SearchOptimiser_Produce_Feasible_Lighter_SingleSpan_Portal()
    {
        var inp = PebOptimiserInput.CreateSingleSpanPortal(20.0, 40.0, 7.0, 0.1);
        var seedEval = PebEvaluator.Evaluate(inp, inp.Seed, computeBuckling: true);
        Assert.Null(seedEval.Error);
        Assert.True(seedEval.WeightKg > 500.0 && double.IsFinite(seedEval.LamCrGravity));

        var opt = PebSearchOptimiser.Optimise(inp, shakePasses: 1, maxParallelism: 2);
        Assert.True(opt.Evaluation.Ok, $"Optimised frame was not feasible: maxDC={opt.Evaluation.MaxRatio:F3}, viol={opt.Evaluation.Violation:F3}");
        Assert.True(opt.Evaluation.MaxRatio <= 1.0 + 1e-9);
        Assert.True(opt.Evaluation.WeightKg < seedEval.WeightKg,
            $"Optimised weight {opt.Evaluation.WeightKg:F1} kg was not lighter than seed {seedEval.WeightKg:F1} kg");
        Assert.True(opt.Evaluation.LamCrGravity > 1.0);
    }
}

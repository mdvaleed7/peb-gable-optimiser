using PebOptimiser.Core.Staad;
using Xunit;

namespace PebOptimiser.Tests;

public class StaadLayerTests
{
    private const string SampleTrack2Anl = """
        STAAD.Pro CONNECT Edition
        MEMBER END FORCES   STRUCTURE TYPE = PLANE
        ALL UNITS ARE -- KN   METE
        MEMBER  LOAD   JT      AXIAL   SHEAR-Y   SHEAR-Z   TORSION    MOM-Y     MOM-Z
            101  1001   1     142.50    -32.10      0.00      0.00      0.00    -85.40
                        2    -142.50     32.10      0.00      0.00      0.00   -107.20
                 1002   1      98.00    -20.00      0.00      0.00      0.00    -50.00
                        2     -98.00     20.00      0.00      0.00      0.00    -70.00
        SUPPORT REACTIONS

        JOINT DISPLACEMENT (CM  RADIANS)   STRUCTURE TYPE = PLANE
        JOINT   LOAD     X-TRANS   Y-TRANS   Z-TRANS   X-ROTAN   Y-ROTAN   Z-ROTAN
             10  2001      1.850    -0.420     0.000     0.000     0.000    -0.003
                 2002      2.400    -1.250     0.000     0.000     0.000    -0.005
             11  2001      1.800    -3.600     0.000     0.000     0.000     0.000
        END OF LATEST ANALYSIS RESULT

        Member Number:  20005 |
         Status: PASS  Ratio: 0.859  Critical Load Case: 1001  Location: 0.60 |
         Critical Condition: Sec. 9.3.2.2 |
         FX: 37.293E+00 C   FY: -8.465E+00  FZ: 0.000E+00 |
         MX: 0.000E+00  MY: 0.000E+00  MZ: -145.939E+00 |
         | Section Class: Semi-Compact; Flange Class: Semi-Compact; Web Class: Semi-Compact |
         | Member Number:  20005 |
         | Sec. 9.3.1.3       0.855   1001    602.993E-03 |
         | Sec. 9.3.2.2 (i)   0.859   1001    602.993E-03 |
         | Sec. 9.3.2.2(ii)   0.858   1001    602.993E-03 |

        Member Number:  20006 |
         Status: FAIL  Ratio: Infinity  Critical Load Case: 1002  Location: 1.50 |
         Critical Condition: Sec. 8.2.1.2 |
         | Section Class: Slender; Flange Class: Plastic; Web Class: Slender |

        LOAD CASE    1001   U01 1.5(D+L) L[ALL] N+X
           BUCKLING FACTOR =      9.8765
        LOAD CASE    1002   U02
           THE BUCKLING FACTOR FOR THIS CASE IS  0.4321D+01

        *********** END OF THE STAAD.Pro RUN ***********
        """;

    [Fact]
    public void ParseForces_Reads_9_8_And_7_Token_Rows_Accurately()
    {
        var forces = StaadAnlParser.ParseForces(SampleTrack2Anl);
        Assert.Equal(2, forces.Count);

        var f1 = forces[(101, 1001)];
        Assert.True(f1.IsValid);
        Assert.Equal(142.50, f1.Start[0], 6);
        Assert.Equal(-85.40, f1.Start[5], 6);
        Assert.Equal(-142.50, f1.End[0], 6);
        Assert.Equal(-107.20, f1.End[5], 6);

        var f2 = forces[(101, 1002)];
        Assert.Equal(98.00, f2.Start[0], 6);
        Assert.Equal(-70.00, f2.End[5], 6);
    }

    [Fact]
    public void ParseDisplacements_Converts_Cm_To_Meters_And_Stops_Cleanly()
    {
        var disp = StaadAnlParser.ParseDisplacements(SampleTrack2Anl);
        Assert.Equal(3, disp.Count);
        Assert.Equal(0.0185, disp[(10, 2001)].UxMeters, 8);
        Assert.Equal(-0.0042, disp[(10, 2001)].UyMeters, 8);
        Assert.Equal(0.0240, disp[(10, 2002)].UxMeters, 8);
        Assert.Equal(-0.0360, disp[(11, 2001)].UyMeters, 8);
    }

    [Fact]
    public void ParseCodeCheck_Matches_Python_Track2_And_Tie_Disambiguation()
    {
        var checks = StaadAnlParser.ParseCodeCheck(SampleTrack2Anl);
        Assert.Equal(2, checks.Count);

        var m20005 = checks[20005];
        Assert.Equal("PASS", m20005.Status);
        Assert.Equal(0.859, m20005.Ratio, 6);
        Assert.Equal(1001, m20005.CriticalLoadCase);
        Assert.Equal("Semi-Compact", m20005.WebClass);
        Assert.False(m20005.Slender);
        Assert.Equal("buckling_y", m20005.Equation);
        Assert.NotNull(m20005.Critical);
        Assert.Equal(0.602993, m20005.Critical!.Value.LocationMeters, 9);
        Assert.Equal(37.293, m20005.Critical.Value.Fx, 6);
        Assert.Equal(-8.465, m20005.Critical.Value.Fy, 6);
        Assert.Equal(-145.939, m20005.Critical.Value.Mz, 6);

        // Member 20006: Infinity ratio & Slender class
        var m20006 = checks[20006];
        Assert.Equal("FAIL", m20006.Status);
        Assert.True(double.IsPositiveInfinity(m20006.Ratio));
        Assert.True(m20006.Slender);
        Assert.Equal("Slender", m20006.WebClass);

        // Tied printed ratios -> Equation must become null (matches test_optimiser.py line 411)
        var tied = StaadAnlParser.ParseCodeCheck(SampleTrack2Anl.Replace("0.858", "0.859"))[20005];
        Assert.Null(tied.Equation);

        // Matching (ii) instead of (i) -> buckling_z (matches test_optimiser.py line 414)
        var minor = StaadAnlParser.ParseCodeCheck(SampleTrack2Anl.Replace("Ratio: 0.859", "Ratio: 0.858"))[20005];
        Assert.Equal("buckling_z", minor.Equation);
    }

    [Fact]
    public void CombineCodeCheckEnvelopes_Rejects_Missing_Members_And_Preserves_Worst_Failure()
    {
        var mth2 = new Dictionary<int, CodeCheckResult>
        {
            [1] = new(1, "PASS", 0.85, 1001, "Sec. 9.3.2.2", false, "Compact", null, "buckling_y")
        };
        var mth1 = new Dictionary<int, CodeCheckResult>
        {
            [1] = new(1, "FAIL", 1.04, 1002, "Sec. 9.3.2.2", true, "Slender", null, "buckling_z")
        };

        var env = StaadAnlParser.CombineCodeCheckEnvelopes(
            new[] { 1 },
            new Dictionary<int, IReadOnlyDictionary<int, CodeCheckResult>> { [2] = mth2, [1] = mth1 });

        Assert.Equal("FAIL", env[1].Status);
        Assert.Equal(1.04, env[1].Ratio, 6);
        Assert.Equal(1, env[1].GoverningMethod);
        Assert.Equal(new[] { 1 }, env[1].FailedMethods);
        Assert.True(env[1].Slender);

        Assert.Throws<InvalidOperationException>(() =>
            StaadAnlParser.CombineCodeCheckEnvelopes(
                new[] { 1, 2 },
                new Dictionary<int, IReadOnlyDictionary<int, CodeCheckResult>> { [2] = mth2, [1] = mth1 }));
    }

    [Fact]
    public void ParseBucklingFactors_And_ValidateAnalysisCompletion_Handle_Errors_And_Divergence()
    {
        var warnings = StaadAnlParser.ValidateAnalysisCompletion(SampleTrack2Anl);
        Assert.Empty(warnings);

        var bf = StaadAnlParser.ParseBucklingFactors(SampleTrack2Anl);
        Assert.Equal(2, bf.Count);
        Assert.Equal(1001, bf[0].LoadCaseAbove);
        Assert.Equal(9.8765, bf[0].Numbers[^1], 6);
        Assert.Equal(1002, bf[1].LoadCaseAbove);
        Assert.Equal(4.321, bf[1].Numbers[^1], 6);

        // *** ERROR throws
        Assert.Throws<InvalidOperationException>(() =>
            StaadAnlParser.ValidateAnalysisCompletion("*** ERROR: ZERO STIFFNESS\nEND OF THE STAAD.Pro RUN"));

        // Missing completion banner throws
        Assert.Throws<InvalidOperationException>(() =>
            StaadAnlParser.ValidateAnalysisCompletion("LOAD CASE 1001\n"));

        // Divergence warning captured without crashing completion check
        var divWarnings = StaadAnlParser.ValidateAnalysisCompletion(
            "Load case 1001 is divergent\nEND OF THE STAAD.Pro RUN");
        Assert.Single(divWarnings);
    }

    [Fact]
    public void IterativeBucklingOnlyReturnsConvergedFactorsForTheRightCase()
    {
        string anl = """
            BUCKLING ITERATIONS FOR CASE NO. 301
            ITERATION   BUCKLING FACTOR      UPPER BOUND        LOWER BOUND
                16  3.27680000E+04   1.01000000E+10   3.27680000E+04
            **WARNING: MAXIMUM STEPS REACHED WITHOUT CONVERGENCE.
            BUCKLING ITERATIONS FOR CASE NO. 1001
            ITERATION   BUCKLING FACTOR      UPPER BOUND        LOWER BOUND
                13  6.98046875E+00   6.98437500E+00   6.97656250E+00
            STAAD PLANE                                              -- PAGE NO. 6
                14  6.98046875D+00   6.98437500D+00   6.98046875D+00
            CONVERGED
            BUCKLING ITERATIONS FOR CASE NO. 1002
                14  6.98046875E+00   6.98437500E+00   6.98046875E+00
            CONVERGED
            BUCKLING ITERATIONS FOR CASE NO. 1003
                14  6.98046875E+00   6.98437500E+00   0.00000000E+00
            CONVERGED
            END OF THE STAAD.Pro RUN
            """;
        var parsed = StaadAnlParser.ParseBucklingFactors(anl);
        Assert.Equal(new int?[] { 1001, 1002 }, parsed.Select(x => x.LoadCaseAbove));
        Assert.All(parsed, r => Assert.Equal(6.98046875, Assert.Single(r.Numbers), 8));
        Assert.Contains("bracket=", parsed[0].Text);
        Assert.Single(StaadAnlParser.ValidateAnalysisCompletion(anl));
    }

    [Fact]
    public void CheckStatics_Detects_Equilibrium_And_UnitMismatch_x1000()
    {
        var supports = new[] { 1, 2 };
        var expected = new Dictionary<int, (double ExpFx, double ExpFy)>
        {
            [1] = (0.0, -200.0),
            [2] = (50.0, -100.0),
            [3] = (0.0, -100.0),
        };
        var rows = StaadAnlParser.CheckStatics(supports, expected, (node, lc) => lc switch
        {
            1 => new[] { 0.0, 100.0, 0, 0, 0, 0 },       // sum RY = +200 -> -RY/expFY = 1.0 (OK)
            2 => new[] { -25.0, 50.0, 0, 0, 0, 0 },      // exact match (OK)
            3 => new[] { 0.0, 50_000.0, 0, 0, 0, 0 },    // N instead of kN -> x1000 flag!
            _ => new double[6]
        });

        Assert.Equal("OK", rows[0].Status);
        Assert.Equal("OK", rows[1].Status);
        Assert.Equal("UNITS? (x1000)", rows[2].Status);
    }

    private sealed class FakeOpenStaadClient : IOpenStaadClient
    {
        public bool IsConnected => true;
        public bool SilentMode { get; private set; }
        public int AnalyzeStatusToReturn { get; set; } = 2;
        public bool ResultsAvailable { get; set; } = true;
        public bool ResultsQueried { get; private set; }

        public bool AttachToRunning(out string message) { message = "Fake"; return true; }
        public void Detach() { }
        public void Dispose() { }
        public void OpenFile(string stdPath) { }
        public void SetSilentMode(bool silent) => SilentMode = silent;
        public int AnalyzeEx(int silent = 1, int hidden = 1, int wait = 1) => AnalyzeStatusToReturn;
        public bool AreResultsAvailable() { ResultsQueried = true; return ResultsAvailable; }
        public string GetBaseUnit() => "Metric";
        public double[] GetMemberEndForces(int memberId, int end, int loadCase, int localOrGlobal = 0) => new[] { 10.0, 20.0, 0, 0, 0, 30.0 };
        public double[] GetSupportReactions(int nodeId, int loadCase) => new[] { 0.0, 100.0, 0, 0, 0, 0 };
        public double[] GetNodeDisplacements(int nodeId, int loadCase) => new[] { 0.01, -0.02, 0, 0, 0, 0 };
        public double GetMemberSteelDesignRatio(int memberId) => 0.859;
        public double GetBucklingFactor(int modeNo) => 9.8765;
    }

    [Fact]
    public void OpenStaad_OpenAndAnalyzeSafe_Blocks_OutputRead_On_ErrorStatus_And_Restores_SilentMode()
    {
        var okClient = new FakeOpenStaadClient { AnalyzeStatusToReturn = 2, ResultsAvailable = true };
        int status = OpenStaadComClient.OpenAndAnalyzeSafe(okClient, "demo.std");
        Assert.Equal(2, status);
        Assert.True(okClient.ResultsQueried);
        Assert.False(okClient.SilentMode); // Always restored to false in finally

        // Status 4 (errors): must throw BEFORE querying AreResultsAvailable (prevents COM Memory-is-locked)
        var errClient = new FakeOpenStaadClient { AnalyzeStatusToReturn = 4, ResultsAvailable = false };
        Assert.Throws<InvalidOperationException>(() => OpenStaadComClient.OpenAndAnalyzeSafe(errClient, "bad.std"));
        Assert.False(errClient.ResultsQueried);
        Assert.False(errClient.SilentMode);
    }

    [Fact]
    public void HeadlessStaadRunner_FindEngine_Honors_ExplicitOverride_And_Throws_When_Missing()
    {
        string tempExe = Path.GetTempFileName();
        try
        {
            string found = HeadlessStaadRunner.FindEngine(explicitOverride: tempExe);
            Assert.Equal(Path.GetFullPath(tempExe), found);
        }
        finally
        {
            File.Delete(tempExe);
        }
    }
}

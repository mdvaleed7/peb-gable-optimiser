using System.Globalization;
using System.Text.RegularExpressions;

namespace PebOptimiser.Core.Staad;

public sealed record MemberEndForcePair(double[] Start, double[] End)
{
    public bool IsValid =>
        Start.Length == 6 && End.Length == 6 &&
        Start.All(double.IsFinite) && End.All(double.IsFinite);
}

public readonly record struct JointDisplacement2D(double UxMeters, double UyMeters)
{
    public bool IsFinite => double.IsFinite(UxMeters) && double.IsFinite(UyMeters);
}

public readonly record struct CodeCheckCritical(double LocationMeters, double Fx, double Fy, double Mz)
{
    public bool IsFinite =>
        double.IsFinite(LocationMeters) && double.IsFinite(Fx) && double.IsFinite(Fy) && double.IsFinite(Mz);
}

public sealed record CodeCheckResult(
    int MemberId,
    string Status,
    double Ratio,
    int CriticalLoadCase,
    string CriticalCondition,
    bool Slender,
    string? WebClass,
    CodeCheckCritical? Critical,
    string? Equation);

public sealed record CodeCheckEnvelope(
    int MemberId,
    string Status,
    double Ratio,
    int CriticalLoadCase,
    string CriticalCondition,
    int GoverningMethod,
    IReadOnlyList<int> FailedMethods,
    bool Slender,
    string? WebClass,
    CodeCheckCritical? Critical,
    string? Equation);

public sealed record BucklingFactorLine(int? LoadCaseAbove, string Text, double[] Numbers);

public sealed record StaticsCheckRow(
    int LoadCase,
    double SumRx,
    double SumRy,
    double ExpFx,
    double ExpFy,
    double? RatioX,
    double? RatioY,
    string Status);

/// <summary>
/// High-performance native C# (.NET 10) parser for STAAD.Pro .ANL output files
/// (PRINT MEMBER FORCES, PRINT JOINT DISPLACEMENTS, IS800 LSD TRACK 2 CHECK CODE,
/// BUCKLING FACTORS, error/divergence screening, and support-reaction statics checks).
/// Matches optimiser.py and openstaad_runner.py semantics 1-to-1.
/// </summary>
public static partial class StaadAnlParser
{
    private static readonly Regex ErrorLineRegex = new(@"\*+\s*ERROR", RegexOptions.Compiled);
    private static readonly Regex DivergenceLineRegex = new(@"\b(divergent|not\s+converged|without\s+convergence|non[- ]?convergence|did\s+not\s+converge)\b", RegexOptions.IgnoreCase | RegexOptions.Compiled);
    private static readonly Regex CommandHeaderRegex = new(@"^\s*\d+\.\s+[A-Z]", RegexOptions.Compiled);
    private static readonly Regex LoadCaseHeadingRegex = new(@"LOAD(?:ING)?\s*(?:CASE)?\s*(?:NO\.?)?\s*(\d{1,6})", RegexOptions.Compiled);
    private static readonly Regex FortranNumberRegex = new(@"[-+]?\d*\.\d+(?:[ED][-+]?\d+)?|[-+]?\d+(?:[ED][-+]?\d+)?", RegexOptions.Compiled);

    private static readonly Regex MemberHeadingRegex = new(@"^\s+(\d+)", RegexOptions.Compiled);
    private static readonly Regex CodeHeadlineRegex = new(
        @"^\s+(\d+).*?Status:\s+(\w+)\s+Ratio:\s+([\d.]+|Infinity)\s+Critical Load Case:\s+(\d+).*?Critical Condition:\s+(.+?)\s*\|",
        RegexOptions.Singleline | RegexOptions.Compiled);
    private static readonly Regex SlenderRegex = new(@"Section Class:\s*Slender", RegexOptions.Compiled);
    private static readonly Regex WebClassRegex = new(@"Web Class:\s*([\w-]+)", RegexOptions.Compiled);
    private static readonly Regex Track2DetailRegex = new(
        @"\|\s*Sec\.\s+9\.3\.(2\.2\s*\(ii?\)|1\.3)\s+([\d.]+)\s+(\d+)\s+([\d.]+(?:E[+-]\d+)?)",
        RegexOptions.Compiled);
    private static readonly Regex LocationRegex = new(@"\bLocation:\s*([-+]?\d+(?:\.\d*)?(?:E[+-]?\d+)?)", RegexOptions.Compiled);
    private static readonly Regex FxRegex = new(@"\bFX:\s*([-+]?\d+(?:\.\d*)?(?:E[+-]?\d+)?)", RegexOptions.Compiled);
    private static readonly Regex FyRegex = new(@"\bFY:\s*([-+]?\d+(?:\.\d*)?(?:E[+-]?\d+)?)", RegexOptions.Compiled);
    private static readonly Regex MzRegex = new(@"\bMZ:\s*([-+]?\d+(?:\.\d*)?(?:E[+-]?\d+)?)", RegexOptions.Compiled);

    /// <summary>
    /// Validates that a STAAD.Pro .ANL output completed cleanly without *** ERROR lines.
    /// Returns any divergence warning lines found (e.g. P-Delta divergence).
    /// </summary>
    public static IReadOnlyList<string> ValidateAnalysisCompletion(string anlText, string sourceName = ".ANL")
    {
        var errors = new List<string>();
        var divergence = new List<string>();
        foreach (string line in SplitLines(anlText))
        {
            if (ErrorLineRegex.IsMatch(line))
                errors.Add(line.Trim());
            else if (DivergenceLineRegex.IsMatch(line))
                divergence.Add(line.Trim());
        }
        if (errors.Count > 0)
            throw new InvalidOperationException($"{sourceName}: {string.Join(" | ", errors.Take(5))}");
        if (!anlText.Contains("END OF THE STAAD.Pro RUN", StringComparison.Ordinal))
            throw new InvalidOperationException($"Incomplete STAAD analysis (missing 'END OF THE STAAD.Pro RUN'): {sourceName}");
        return divergence;
    }

    /// <summary>
    /// Parses PRINT MEMBER FORCES tables into {(memberId, loadCase) -> (start[6], end[6])}.
    /// Handles STAAD 9-token (new member + LC), 8-token (continuation LC), and 7-token (end row) lines.
    /// </summary>
    public static Dictionary<(int MemberId, int LoadCase), MemberEndForcePair> ParseForces(string anlText)
    {
        var raw = new Dictionary<(int MemberId, int LoadCase), List<double[]>>();
        bool inSection = false;
        int currentMember = 0;
        (int MemberId, int LoadCase)? currentKey = null;

        foreach (string line in SplitLines(anlText))
        {
            if (line.Contains("MEMBER END FORCES", StringComparison.Ordinal))
            {
                inSection = true;
                continue;
            }
            if (line.Contains("SUPPORT REACTIONS", StringComparison.Ordinal) ||
                line.Contains("JOINT DISPLACEMENT", StringComparison.Ordinal))
            {
                inSection = false;
                continue;
            }
            if (!inSection) continue;

            if (!TryParseAllDoubles(line, out double[] nums)) continue;
            if (nums.Length is < 7 or > 9) continue;

            if (nums.Length == 9)
                currentMember = (int)nums[0];
            if (nums.Length >= 8)
            {
                currentKey = (currentMember, (int)nums[^8]);
                raw[currentKey.Value] = new List<double[]>(2);
            }
            if (currentKey is not null && raw.TryGetValue(currentKey.Value, out var rows))
            {
                var vec = new double[6];
                Array.Copy(nums, nums.Length - 6, vec, 0, 6);
                rows.Add(vec);
            }
        }

        var result = new Dictionary<(int MemberId, int LoadCase), MemberEndForcePair>(raw.Count);
        foreach (var (key, rows) in raw)
        {
            if (rows.Count == 2)
                result[key] = new MemberEndForcePair(rows[0], rows[1]);
        }
        return result;
    }

    /// <summary>
    /// Parses PRINT JOINT DISPLACEMENTS (CM) tables into {(jointId, loadCase) -> (ux, uy) in metres}.
    /// </summary>
    public static Dictionary<(int JointId, int LoadCase), JointDisplacement2D> ParseDisplacements(string anlText)
    {
        var result = new Dictionary<(int JointId, int LoadCase), JointDisplacement2D>();
        bool inSection = false;
        int currentJoint = 0;

        foreach (string line in SplitLines(anlText))
        {
            if (line.Contains("JOINT DISPLACEMENT (CM", StringComparison.Ordinal))
            {
                inSection = true;
                continue;
            }
            if (inSection && (line.Contains("END OF LATEST", StringComparison.Ordinal) || CommandHeaderRegex.IsMatch(line)))
            {
                inSection = false;
                continue;
            }
            if (!inSection) continue;

            if (!TryParseAllDoubles(line, out double[] nums)) continue;
            if (nums.Length == 8)
                currentJoint = (int)nums[0];
            if (nums.Length is 7 or 8)
            {
                int lc = (int)nums[^7];
                result[(currentJoint, lc)] = new JointDisplacement2D(nums[^6] / 100.0, nums[^5] / 100.0);
            }
        }
        return result;
    }

    /// <summary>
    /// Parses STAAD.Pro IS 800 LSD CHECK CODE (TRACK 2) member summaries and continuation tables.
    /// Matches optimiser.py parse_code_check() including Infinity ratios, Web Class, critical station
    /// refinement (602.993E-03 m), and Sec. 9.3.2.2 (i)/(ii) vs Sec. 9.3.1.3 tie disambiguation.
    /// </summary>
    public static Dictionary<int, CodeCheckResult> ParseCodeCheck(string anlText)
    {
        var outMap = new Dictionary<int, CodeCheckResult>();
        var blocks = anlText.Split("Member Number:");
        for (int i = 1; i < blocks.Length; i++)
        {
            string block = blocks[i];
            var heading = MemberHeadingRegex.Match(block);
            if (!heading.Success) continue;
            int mid = int.Parse(heading.Groups[1].Value, CultureInfo.InvariantCulture);

            var m = CodeHeadlineRegex.Match(block);
            if (m.Success)
            {
                string status = m.Groups[2].Value;
                string ratioStr = m.Groups[3].Value;
                double ratio = ratioStr.Equals("Infinity", StringComparison.Ordinal)
                    ? double.PositiveInfinity
                    : double.Parse(ratioStr, CultureInfo.InvariantCulture);
                int loadCase = int.Parse(m.Groups[4].Value, CultureInfo.InvariantCulture);
                string condition = m.Groups[5].Value.Trim();
                bool slender = SlenderRegex.IsMatch(block);
                var webMatch = WebClassRegex.Match(block);
                string? webClass = webMatch.Success ? webMatch.Groups[1].Value : null;

                CodeCheckCritical? crit = null;
                var mLoc = LocationRegex.Match(block);
                var mFx = FxRegex.Match(block);
                var mFy = FyRegex.Match(block);
                var mMz = MzRegex.Match(block);
                if (mLoc.Success && mFx.Success && mFy.Success && mMz.Success)
                {
                    crit = new CodeCheckCritical(
                        double.Parse(mLoc.Groups[1].Value, CultureInfo.InvariantCulture),
                        double.Parse(mFx.Groups[1].Value, CultureInfo.InvariantCulture),
                        double.Parse(mFy.Groups[1].Value, CultureInfo.InvariantCulture),
                        double.Parse(mMz.Groups[1].Value, CultureInfo.InvariantCulture));
                }

                outMap[mid] = new CodeCheckResult(mid, status, ratio, loadCase, condition, slender, webClass, crit, null);
            }

            if (!outMap.TryGetValue(mid, out var row) || row.Critical is null)
                continue;

            var cVal = row.Critical.Value;
            bool equationAssigned = row.Equation is not null;
            string? eq = row.Equation;
            CodeCheckCritical updatedCrit = cVal;

            foreach (Match dm in Track2DetailRegex.Matches(block))
            {
                string clause = dm.Groups[1].Value;
                double ur = double.Parse(dm.Groups[2].Value, CultureInfo.InvariantCulture);
                int lc = int.Parse(dm.Groups[3].Value, CultureInfo.InvariantCulture);
                double pos = double.Parse(dm.Groups[4].Value, CultureInfo.InvariantCulture);

                if (lc != row.CriticalLoadCase || ur != row.Ratio || Math.Abs(pos - cVal.LocationMeters) > 0.0051 ||
                    !row.CriticalCondition.EndsWith("9.3." + clause[..3], StringComparison.Ordinal))
                {
                    continue;
                }

                string key = clause == "1.3" ? "linear" : clause.Contains("(ii)", StringComparison.Ordinal) ? "buckling_z" : "buckling_y";
                if (equationAssigned)
                {
                    // Tied printed ratios cannot identify a unique governing equation.
                    eq = null;
                    break;
                }
                eq = key;
                equationAssigned = true;
                updatedCrit = cVal with { LocationMeters = pos };
            }

            outMap[mid] = row with { Equation = eq, Critical = updatedCrit };
        }
        return outMap;
    }

    /// <summary>
    /// Combines multiple STAAD IS800 code-check runs (e.g. MTH 1 and MTH 2), requiring complete
    /// member coverage in every run and preserving the worst ratio and any failure.
    /// </summary>
    public static Dictionary<int, CodeCheckEnvelope> CombineCodeCheckEnvelopes(
        IEnumerable<int> expectedMembers,
        IReadOnlyDictionary<int, IReadOnlyDictionary<int, CodeCheckResult>> runsByMethod)
    {
        var expected = expectedMembers.Distinct().ToList();
        foreach (var (method, checks) in runsByMethod)
        {
            var missing = expected.Where(m => !checks.ContainsKey(m)).ToList();
            if (missing.Count > 0)
                throw new InvalidOperationException($"Missing STAAD code checks in MTH {method}: {missing.Count}, e.g. member {missing.Min()}.");
        }

        var envelope = new Dictionary<int, CodeCheckEnvelope>(expected.Count);
        foreach (int mid in expected)
        {
            int peakMethod = 0;
            CodeCheckResult? peak = null;
            double peakScore = double.NegativeInfinity;
            var failedMethods = new List<int>();
            bool anySlender = false;

            foreach (var (method, checks) in runsByMethod)
            {
                var r = checks[mid];
                if (r.Slender) anySlender = true;
                if (!r.Status.Equals("PASS", StringComparison.OrdinalIgnoreCase) || !double.IsFinite(r.Ratio))
                    failedMethods.Add(method);
                double score = double.IsFinite(r.Ratio) ? r.Ratio : double.PositiveInfinity;
                if (peak is null || score > peakScore)
                {
                    peak = r;
                    peakMethod = method;
                    peakScore = score;
                }
            }

            if (peak is null)
                throw new InvalidOperationException($"No STAAD runs provided for member {mid}.");

            envelope[mid] = new CodeCheckEnvelope(
                mid,
                failedMethods.Count > 0 ? "FAIL" : "PASS",
                peak.Ratio,
                peak.CriticalLoadCase,
                peak.CriticalCondition,
                peakMethod,
                failedMethods,
                anySlender,
                peak.WebClass,
                peak.Critical,
                peak.Equation);
        }
        return envelope;
    }

    /// <summary>
    /// Tolerant .ANL scan for elastic buckling factor lines (including Fortran D+01 notation).
    /// </summary>
    public static List<BucklingFactorLine> ParseBucklingFactors(string anlText)
    {
        var rows = new List<BucklingFactorLine>();
        int? lastLc = null;
        int? iterativeLc = null;
        double[]? trial = null;
        foreach (string line in SplitLines(anlText))
        {
            string upper = line.ToUpperInvariant().Trim();
            var iterativeCase = Regex.Match(upper, @"\bBUCKLING ITERATIONS FOR CASE NO\.?\s*(\d+)\b");
            if (iterativeCase.Success)
            {
                iterativeLc = int.Parse(iterativeCase.Groups[1].Value, CultureInfo.InvariantCulture);
                lastLc = iterativeLc;
                trial = null;
                continue;
            }
            if (iterativeLc is int lc)
            {
                if (DivergenceLineRegex.IsMatch(upper))
                {
                    iterativeLc = null;
                    trial = null;
                    continue;
                }
                if (upper == "CONVERGED")
                {
                    // Only a completed bracket is evidence; never emit unconverged trial factors.
                    if (trial is { } v && v[1] > 0 && v[2] >= v[1] && v[1] >= v[3] && v[3] > 0)
                        rows.Add(new BucklingFactorLine(lc, FormattableString.Invariant(
                            $"CONVERGED ITERATIVE BUCKLING: factor={v[1]:G12}, bracket=[{v[3]:G12}, {v[2]:G12}]"),
                            new[] { v[1] }));
                    iterativeLc = null;
                    trial = null;
                    continue;
                }
                // The numeric table can continue across printed page headers.
                if (Regex.IsMatch(upper, @"^\d+\s+[-+.\dED]+\s+[-+.\dED]+\s+[-+.\dED]+$") &&
                    TryParseAllDoubles(upper.Replace('D', 'E'), out var parsed) &&
                    parsed.Length == 4 && parsed.All(double.IsFinite))
                    trial = parsed;
                continue;
            }

            var lcMatch = LoadCaseHeadingRegex.Match(upper);
            if (lcMatch.Success)
                lastLc = int.Parse(lcMatch.Groups[1].Value, CultureInfo.InvariantCulture);

            if (upper.Contains("BUCKLING", StringComparison.Ordinal) && upper.Contains("FACTOR", StringComparison.Ordinal))
            {
                var nums = new List<double>();
                foreach (Match nm in FortranNumberRegex.Matches(upper))
                {
                    string tok = nm.Value.Replace('D', 'E');
                    if (double.TryParse(tok, NumberStyles.Float, CultureInfo.InvariantCulture, out double v) &&
                        double.IsFinite(v))
                        nums.Add(v);
                }
                if (nums.Count > 0) rows.Add(new BucklingFactorLine(lastLc, line.Trim(), nums.ToArray()));
            }
        }
        return rows;
    }

    /// <summary>
    /// Verifies global force equilibrium: sum of support reactions vs. expected applied load totals.
    /// Flags unit mismatches (e.g. N vs kN -> "UNITS? (x1000)").
    /// </summary>
    public static List<StaticsCheckRow> CheckStatics(
        IReadOnlyList<int> supportNodes,
        IReadOnlyDictionary<int, (double ExpFx, double ExpFy)> expectedTotals,
        Func<int, int, double[]> reactionReader,
        double tol = 0.01)
    {
        var rows = new List<StaticsCheckRow>(expectedTotals.Count);
        foreach (var (lc, (expFx, expFy)) in expectedTotals.OrderBy(kv => kv.Key))
        {
            double rx = 0.0, ry = 0.0;
            foreach (int node in supportNodes)
            {
                double[] r = reactionReader(node, lc);
                if (r.Length < 2) throw new InvalidOperationException($"Reaction vector for node {node}, LC {lc} has length {r.Length}.");
                rx += r[0];
                ry += r[1];
            }

            double? ratioX = Math.Abs(expFx) > 1e-6 ? (-rx / expFx) : null;
            double? ratioY = Math.Abs(expFy) > 1e-6 ? (-ry / expFy) : null;
            bool ok = (ratioX is null || Math.Abs(ratioX.Value - 1.0) < tol) &&
                      (ratioY is null || Math.Abs(ratioY.Value - 1.0) < tol);
            bool unit1000 = (ratioX.HasValue && Math.Abs(Math.Abs(ratioX.Value) - 1000.0) < 50.0) ||
                            (ratioY.HasValue && Math.Abs(Math.Abs(ratioY.Value) - 1000.0) < 50.0);
            string status = ok ? "OK" : unit1000 ? "UNITS? (x1000)" : "CHECK";
            rows.Add(new StaticsCheckRow(lc, rx, ry, expFx, expFy, ratioX, ratioY, status));
        }
        return rows;
    }

    private static bool TryParseAllDoubles(string line, out double[] values)
    {
        var parts = line.Split((char[]?)null, StringSplitOptions.RemoveEmptyEntries);
        if (parts.Length == 0)
        {
            values = Array.Empty<double>();
            return false;
        }
        var arr = new double[parts.Length];
        for (int i = 0; i < parts.Length; i++)
        {
            if (!double.TryParse(parts[i], NumberStyles.Float, CultureInfo.InvariantCulture, out arr[i]))
            {
                values = Array.Empty<double>();
                return false;
            }
        }
        values = arr;
        return true;
    }

    private static IEnumerable<string> SplitLines(string text)
    {
        using var sr = new StringReader(text);
        while (sr.ReadLine() is { } line)
            yield return line;
    }
}

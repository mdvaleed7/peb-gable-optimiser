using PebOptimiser.Core.Model;

namespace PebOptimiser.Core.Staad;

public sealed record StaadScreeningResult(string Title, string Detail, bool HasFailure);

/// <summary>
/// Classifies extraction evidence, not engineering acceptance. Matching path/member/load IDs
/// cannot establish model parity, SLS acceptance or stability coverage on their own.
/// </summary>
public static class StaadScreening
{
    public static StaadScreeningResult Assess(FrameModel model, StdExportPaths paths,
        HeadlessStaadRunResult uls, HeadlessStaadRunResult sls, double target)
    {
        static bool IsRunFor(string path, HeadlessStaadRunResult run) =>
            string.Equals(Path.GetFullPath(path), Path.GetFullPath(run.StdPath), StringComparison.Ordinal) &&
            string.Equals(Path.GetFullPath(Path.ChangeExtension(path, ".ANL")),
                Path.GetFullPath(run.AnlPath), StringComparison.OrdinalIgnoreCase);
        if (!IsRunFor(paths.UlsPath, uls) || !IsRunFor(paths.SlsPath, sls))
            return new("STAAD RESULTS NOT VERIFIED", "Output identity disagrees with the exported models.", true);
        if (model.Input.DesignCode != "2007" || !double.IsFinite(target) || target <= 0 || target > 1)
            return new("STAAD RESULTS NOT VERIFIED", "Unsupported design edition or invalid utilization target.", true);
        if (uls.DivergenceWarnings.Count > 0 || sls.DivergenceWarnings.Count > 0)
            return new("STAAD RESULTS NOT VERIFIED", "Solver divergence warnings exist.", true);

        var memberIds = model.Members.Select(m => m.Id).ToHashSet();
        var ulsCases = model.Uls.Select(c => c.Lc).ToHashSet();
        var requiredSls = from node in StdExporter.GetSlsCheckNodes(model)
                          from c in model.Sls
                          select (node, c.Lc);
        var failed = uls.CodeChecks.Values.Where(c =>
            string.Equals(c.Status, "FAIL", StringComparison.OrdinalIgnoreCase) ||
            (double.IsFinite(c.Ratio) && c.Ratio > target)).Select(c => c.MemberId).OrderBy(id => id).ToArray();
        if (failed.Length > 0)
            return new("STAAD MEMBER CHECKS FAILED",
                $"Target {target:G}: {failed.Length} reported failure(s); example member IDs {string.Join(", ", failed.Take(8))}.", true);

        int missing = memberIds.Count(id => !uls.CodeChecks.TryGetValue(id, out var c) ||
            c.MemberId != id || !string.Equals(c.Status, "PASS", StringComparison.OrdinalIgnoreCase) ||
            !double.IsFinite(c.Ratio) || c.Ratio < 0 || !ulsCases.Contains(c.CriticalLoadCase));
        int missingSls = requiredSls.Count(key => !sls.JointDisplacements.TryGetValue(key, out var d) || !d.IsFinite);
        if (memberIds.Count == 0 || ulsCases.Count == 0 || model.Sls.Count == 0 ||
            missing > 0 || missingSls > 0 || !memberIds.SetEquals(uls.CodeChecks.Keys))
            return new("STAAD RESULTS NOT VERIFIED",
                $"Code-check coverage/identity incomplete: {missing} missing or invalid expected member checks, {missingSls} missing or invalid SLS displacements.", true);

        return new("STAAD OUTPUT SCREENED — DESIGN NOT VERIFIED",
            "Required MTH2 member checks and SLS displacements were found. MTH1, SLS limits, equilibrium, model parity and stability require separate verification.", false);
    }
}

using System.Globalization;
using System.Text;
using System.Text.Json;

namespace PebOptimiser.Core.Model;

public sealed record StdExportPaths(string UlsPath, string? Mth1Path, string SlsPath, string BucklingPath, string StationMapPath);

/// <summary>
/// Generates STAAD.Pro .std input files (ULS P-Delta + IS 800 LSD PARAMETER block, companion MTH1,
/// SLS, BUCKLING) and station_map.json with strict 72-character line-length enforcement.
/// Matches peb_frame_model.FrameModel.write_std() and optimiser.export_std().
/// </summary>
public static class StdExporter
{
    public static List<string> FormatRanges(IEnumerable<int> ids)
    {
        int[] sorted = ids.Distinct().OrderBy(x => x).ToArray();
        var result = new List<string>();
        int i = 0;
        while (i < sorted.Length)
        {
            int j = i;
            while (j + 1 < sorted.Length && sorted[j + 1] == sorted[j] + 1) j++;
            result.Add(j > i ? $"{sorted[i]} TO {sorted[j]}" : $"{sorted[i]}");
            i = j + 1;
        }
        return result;
    }

    public static List<string> WrapCommand(string head, IEnumerable<int> ids)
    {
        var toks = FormatRanges(ids);
        var lines = new List<string>();
        string cur = head;
        foreach (string t in toks)
        {
            if (cur.Length + t.Length + 3 > 72)
            {
                lines.Add(cur + " -");
                cur = "";
            }
            cur = string.IsNullOrEmpty(cur) ? t : $"{cur} {t}";
        }
        lines.Add(cur);
        return lines;
    }

    public static List<string> WrapPairs(IReadOnlyList<(int Lc, double Factor)> pairs, int perLine = 5)
    {
        var toks = pairs.Select(p => $"{p.Lc} {p.Factor.ToString("G", CultureInfo.InvariantCulture)}").ToList();
        var lines = new List<string>();
        for (int i = 0; i < toks.Count; i += perLine)
            lines.Add(string.Join(" ", toks.Skip(i).Take(perLine)));
        for (int k = 0; k < lines.Count - 1; k++)
            lines[k] += " -";
        return lines;
    }

    public static string BuildStdContent(FrameModel mdl, string kind)
    {
        string k = kind.ToUpperInvariant();
        if (k == "BUCKLING" && !mdl.Input.BucklingEigen && mdl.Input.BucklingMaxSteps is < 1 or > 100)
            throw new ArgumentOutOfRangeException(nameof(mdl), "Iterative buckling MAXSTEPS must be in [1, 100].");
        var L = BuildHeader(mdl, k);
        var prim = new List<int> { 1, 2 };
        prim.AddRange(mdl.LcLl);
        prim.AddRange(mdl.LcCl);

        List<LoadCombo> combos;
        string mode;
        if (k == "ULS")
        {
            prim.AddRange(mdl.LcWl);
            prim.Add(301);
            prim.AddRange(mdl.LcNl);
            combos = mdl.Uls;
            mode = "REPEAT";
        }
        else if (k == "SLS")
        {
            prim.AddRange(mdl.LcWl);
            prim.AddRange(mdl.VirtualCases.Keys.OrderBy(x => x));
            combos = mdl.Sls;
            mode = "COMB";
        }
        else if (k == "BUCKLING")
        {
            prim.Add(301);
            prim.AddRange(mdl.LcNl);
            combos = mdl.Uls.Where(c => c.GravityOnly).ToList();
            mode = "REPEAT";
        }
        else
        {
            throw new ArgumentException($"Unsupported .std kind '{kind}'.");
        }

        foreach (int lc in prim)
            L.AddRange(FormatLoadCase(mdl.Cases[lc]));
        foreach (var c in combos)
        {
            if (mode == "REPEAT")
            {
                L.Add($"LOAD {c.Lc} TITLE {c.Title}");
                L.Add("REPEAT LOAD");
                L.AddRange(WrapPairs(c.Pairs));
            }
            else
            {
                L.Add($"LOAD COMBINATION {c.Lc} {c.Title}");
                L.AddRange(WrapPairs(c.Pairs));
            }
        }

        L.Add(k switch
        {
            "ULS" => "PDELTA 20 ANALYSIS SMALLDELTA PRINT STATICS CHECK",
            "SLS" => "PERFORM ANALYSIS PRINT STATICS CHECK",
            _ => mdl.Input.BucklingEigen ? "PERFORM BUCKLING EIGEN" : $"PERFORM BUCKLING ANALYSIS MAXSTEPS {mdl.Input.BucklingMaxSteps}"
        });
        L.Add("FINISH");

        ValidateLineLengths(L);
        return string.Join("\r\n", L) + "\r\n";
    }

    public static StdExportPaths ExportDesignSuite(
        FrameModel mdl,
        string outputFolder,
        int flyEvery,
        double dcTarget = 1.0,
        double rafterDeflLimit = 180.0,
        double eaveDriftLimit = 150.0,
        IReadOnlyDictionary<int, double>? governingLx = null,
        IReadOnlyDictionary<int, int>? stiffenerLayout = null,
        bool includeForcePrints = true)
    {
        Directory.CreateDirectory(outputFolder);
        bool is2026 = mdl.Input.DesignCode == "2026";
        string name = mdl.Input.Name;

        string ulsPath = Path.Combine(outputFolder, $"{name}_ULS_PDELTA.std");
        string slsPath = Path.Combine(outputFolder, $"{name}_SLS.std");
        string bklPath = Path.Combine(outputFolder, $"{name}_BUCKLING.std");
        string? mth1Path = null;

        // ULS
        var ulsLines = BuildStdContent(mdl, "ULS").Split("\r\n", StringSplitOptions.RemoveEmptyEntries).ToList();
        ulsLines.RemoveAt(ulsLines.Count - 1); // drop FINISH
        ulsLines.AddRange(WrapCommand("LOAD LIST", mdl.Uls.Select(c => c.Lc)));
        if (includeForcePrints || is2026)
            ulsLines.Add("PRINT MEMBER FORCES ALL");

        if (!is2026)
        {
            mth1Path = Path.Combine(outputFolder, $"{name}_ULS_MTH1.std");
            var mth1Lines = new List<string>(ulsLines);
            mth1Lines.AddRange(BuildIs800DesignBlock(mdl, flyEvery, dcTarget, method: 1, governingLx, stiffenerLayout));
            mth1Lines.Add("FINISH");
            ValidateLineLengths(mth1Lines);
            File.WriteAllText(mth1Path, string.Join("\r\n", mth1Lines) + "\r\n", Encoding.ASCII);

            ulsLines.AddRange(BuildIs800DesignBlock(mdl, flyEvery, dcTarget, method: 2, governingLx, stiffenerLayout));
        }
        else
        {
            ulsLines.Add("* Analysis only. IS 800:2026 resistance evaluated outside STAAD.");
        }
        ulsLines.Add("FINISH");
        ValidateLineLengths(ulsLines);
        File.WriteAllText(ulsPath, string.Join("\r\n", ulsLines) + "\r\n", Encoding.ASCII);

        // SLS
        var slsLines = BuildStdContent(mdl, "SLS").Split("\r\n", StringSplitOptions.RemoveEmptyEntries).ToList();
        slsLines.RemoveAt(slsLines.Count - 1);
        slsLines.Add($"* SLS limits (IS 800 Table 6): rafter defl <= L/{rafterDeflLimit:G}, eave drift <= H/{eaveDriftLimit:G}");
        slsLines.AddRange(WrapCommand("LOAD LIST", mdl.Sls.Select(c => c.Lc)));
        slsLines.Add(includeForcePrints
            ? "PRINT JOINT DISPLACEMENTS ALL"
            : string.Join("\r\n", WrapCommand("PRINT JOINT DISPLACEMENTS LIST", GetSlsCheckNodes(mdl))));
        slsLines.Add("FINISH");
        ValidateLineLengths(slsLines);
        File.WriteAllText(slsPath, string.Join("\r\n", slsLines) + "\r\n", Encoding.ASCII);

        // BUCKLING
        File.WriteAllText(bklPath, BuildStdContent(mdl, "BUCKLING"), Encoding.ASCII);

        // station_map.json
        string smapPath = Path.Combine(outputFolder, "station_map.json");
        var smap = new
        {
            name = mdl.Input.Name,
            units = "METER KN",
            fy_MPa = mdl.Input.FyMpa,
            design_code = mdl.Input.DesignCode,
            members = mdl.Members.Select(m => new
            {
                id = m.Id, line = m.LineIndex, line_name = m.LineName, j = m.J,
                start = m.StartNode, end = m.EndNode, reversed = m.Reversed,
                L = m.Length, D_a = m.Da, D_b = m.Db, f1 = m.F1, f3 = m.F3, sign_ic = m.SignIc
            }),
            supports = mdl.Supports,
            uls = mdl.Uls.Select(c => new { lc = c.Lc, title = c.Title, gravity_only = c.GravityOnly }),
            sls = mdl.Sls.Select(c => new { lc = c.Lc, title = c.Title }),
            expected_totals = mdl.Cases.Keys.OrderBy(x => x).ToDictionary(
                lc => lc.ToString(CultureInfo.InvariantCulture),
                lc => { var t = mdl.CaseTotals(lc); return new { FX = t.Fx, FY = t.Fy }; })
        };
        File.WriteAllText(smapPath, JsonSerializer.Serialize(smap, new JsonSerializerOptions { WriteIndented = true }));

        return new StdExportPaths(ulsPath, mth1Path, slsPath, bklPath, smapPath);
    }

    public static List<int> GetSlsCheckNodes(FrameModel mdl)
    {
        var nodes = new SortedSet<int>();
        for (int c = 0; c <= mdl.Input.Spans.Length; c++) nodes.Add(mdl.ColTopNode(c));
        foreach (var ln in mdl.Lines.Where(l => l.Type == "raf"))
            foreach (var st in ln.Stations) nodes.Add(st.NodeId);
        foreach (var ci in mdl.CraneInfo) { nodes.Add(ci.Tips.Left); nodes.Add(ci.Tips.Right); }
        return nodes.ToList();
    }

    private static List<string> BuildIs800DesignBlock(
        FrameModel mdl, int flyEvery, double dcTarget, int method,
        IReadOnlyDictionary<int, double>? governingLx, IReadOnlyDictionary<int, int>? stiffenerLayout)
    {
        if (mdl.Input.DesignCode == "2026")
            throw new InvalidOperationException("STAAD IS800 LSD is not an IS 800:2026 resistance check.");

        var ls = mdl.ComputeRestraintLengths(flyEvery);
        var L = new List<string>
        {
            "PARAMETER 1",
            "CODE IS800 LSD",
            string.Format(CultureInfo.InvariantCulture, "FYLD {0:G} ALL", mdl.Input.FyMpa * 1000.0),
            string.Format(CultureInfo.InvariantCulture, "FU {0:G} ALL", mdl.Input.FuMpa * 1000.0),
            "STP 2 ALL"
        };

        var welded = mdl.Members.Select(m => m.Id).OrderBy(x => x).ToList();
        if (welded.Count > 0)
        {
            L.AddRange(WrapCommand($"MTH {method} MEMB", welded));
            L.AddRange(WrapCommand("CMX 1 MEMB", welded));
            var cols = welded.Where(id => mdl.Lines[mdl.MemberById[id].LineIndex].Type == "col").ToList();
            var nonCols = welded.Where(id => mdl.Lines[mdl.MemberById[id].LineIndex].Type != "col").ToList();
            if (cols.Count > 0) L.AddRange(WrapCommand("CMZ 0.9 MEMB", cols));
            if (nonCols.Count > 0) L.AddRange(WrapCommand("CMZ 1 MEMB", nonCols));
        }

        if (Math.Abs(dcTarget - 1.0) > 1e-9)
            L.Add(string.Format(CultureInfo.InvariantCulture, "RATIO {0:G} ALL", dcTarget));

        void AddLengthGroup(string param, Func<int, double> selector)
        {
            var groups = new SortedDictionary<double, List<int>>();
            foreach (int mid in welded)
            {
                double val = Math.Round(selector(mid), 3);
                if (!groups.TryGetValue(val, out var list)) groups[val] = list = new List<int>();
                list.Add(mid);
            }
            foreach (var (val, mids) in groups)
                foreach (string r in FormatRanges(mids))
                    L.Add(string.Format(CultureInfo.InvariantCulture, "{0} {1:G} MEMB {2}", param, val, r));
        }

        AddLengthGroup("LZ", mid => ls[mid].Lz);
        AddLengthGroup("LY", mid => ls[mid].Ly);
        AddLengthGroup("LX", mid => governingLx is not null && governingLx.TryGetValue(mid, out double lx) ? lx : ls[mid].LIn);

        if (stiffenerLayout is { Count: > 0 })
        {
            var stiff = new SortedDictionary<double, List<int>>();
            foreach (var (mid, k) in stiffenerLayout)
            {
                if (k <= 0 || !mdl.MemberById.TryGetValue(mid, out var m)) continue;
                double spacing = Math.Round(m.Length / k, 3);
                if (!stiff.TryGetValue(spacing, out var list)) stiff[spacing] = list = new List<int>();
                list.Add(mid);
            }
            if (stiff.Count > 0)
            {
                var allStiff = stiff.Values.SelectMany(x => x).OrderBy(x => x).ToList();
                foreach (string r in FormatRanges(allStiff)) L.Add($"TST 1 MEMB {r}");
                foreach (var (val, mids) in stiff)
                    foreach (string r in FormatRanges(mids))
                        L.Add(string.Format(CultureInfo.InvariantCulture, "TSP {0:G} MEMB {1}", val, r));
            }
        }

        L.Add("TRACK 2 ALL");
        L.Add("CHECK CODE ALL");
        return L;
    }

    private static List<string> BuildHeader(FrameModel mdl, string kind)
    {
        var fi = mdl.Input;
        var ic = CultureInfo.InvariantCulture;
        var L = new List<string>
        {
            "STAAD PLANE",
            $"* {fi.Name} - {kind}",
            $"* Generated by PebOptimiser.Core (.NET 10). Units METER KN. IS 800:{fi.DesignCode} (LSM).",
            string.Format(ic, "* Spans [{0}] m, eave {1:G} m, slope 1:{2:G3}, roof {3}, bay {4:G} m",
                string.Join(", ", fi.Spans.Select(s => s.ToString("G", ic))), fi.EaveHeight, 1.0 / fi.Slope, fi.Roof, fi.Bay),
            $"* Interior columns: {fi.InteriorColumns}; bases ext {fi.BaseExt}, int {fi.BaseInt}",
            "* TAPERED f1..f7 = start D, tw, end D, top bf, top tf, bottom bf, bottom tf (STAAD TR.20.3)"
        };
        if (fi.Loads.WindCases.Count > 0 && !fi.Loads.CpeVerified)
            L.Add("* !!! WIND Cpe VALUES ARE DEMO PLACEHOLDERS - NOT VERIFIED FOR ISSUE. !!!");

        L.Add("UNIT METER KN");
        L.Add("JOINT COORDINATES");
        foreach (var (nid, (x, y)) in mdl.Nodes.OrderBy(kv => kv.Key))
            L.Add(string.Format(ic, "{0} {1:F4} {2:F4} 0", nid, x, y));

        L.Add("MEMBER INCIDENCES");
        foreach (var m in mdl.Members)
            L.Add($"{m.Id} {m.StartNode} {m.EndNode}");

        L.Add("DEFINE MATERIAL START");
        L.Add("ISOTROPIC STEEL");
        L.Add(string.Format(ic, "E {0:G6}", SteelConstants.ESteel));
        L.Add(string.Format(ic, "POISSON {0:G}", SteelConstants.Poisson));
        L.Add(string.Format(ic, "DENSITY {0:F4}", SteelConstants.GammaSteel * fi.Loads.SwFactor));
        L.Add(string.Format(ic, "ALPHA {0:G}", SteelConstants.AlphaT));
        L.Add("DAMP 0.03");
        L.Add("TYPE STEEL");
        L.Add("END DEFINE MATERIAL");
        L.Add("MEMBER PROPERTY");

        foreach (var m in mdl.Members)
        {
            var p = m.Plates;
            var (bt, tt, bb, tb) = m.TopIsOuter
                ? (p.BfOut, p.TfOut, p.BfIn, p.TfIn)
                : (p.BfIn, p.TfIn, p.BfOut, p.TfOut);
            L.Add(string.Format(ic, "{0} TAPERED {1:F4} {2:F4} {3:F4} {4:F4} {5:F4} {6:F4} {7:F4}",
                m.Id, m.F1, p.Tw, m.F3, bt, tt, bb, tb));
        }

        L.Add("CONSTANTS");
        L.Add("MATERIAL STEEL ALL");
        L.Add("SUPPORTS");
        foreach (var (nd, sup) in mdl.Supports.OrderBy(kv => kv.Key))
            L.Add($"{nd} {sup}");

        if (mdl.Releases.Count > 0)
        {
            L.Add("MEMBER RELEASE");
            foreach (var (mid, end) in mdl.Releases)
                L.Add($"{mid} {end} MZ");
        }
        return L;
    }

    private static List<string> FormatLoadCase(LoadCaseDef c)
    {
        var ic = CultureInfo.InvariantCulture;
        string head = $"LOAD {c.Lc}" + (string.IsNullOrEmpty(c.LoadType) ? "" : $" LOADTYPE {c.LoadType}") + $" TITLE {c.Title}";
        var L = new List<string> { head };
        if (c.SelfWeight) L.Add("SELFWEIGHT Y -1");

        var mem = c.Items.Where(it => it.IsMember).ToList();
        var jnt = c.Items.Where(it => !it.IsMember).ToList();
        if (mem.Count > 0)
        {
            L.Add("MEMBER LOAD");
            var groups = new Dictionary<(string Dir, double W), List<int>>();
            foreach (var it in mem)
            {
                var key = (it.Direction, Math.Round(it.WOrFx, 6));
                if (!groups.TryGetValue(key, out var list)) groups[key] = list = new List<int>();
                list.Add(it.TargetId);
            }
            foreach (var ((dir, w), ids) in groups)
                foreach (string r in FormatRanges(ids))
                    L.Add(string.Format(ic, "{0} UNI {1} {2:G6}", r, dir, w));
        }
        if (jnt.Count > 0)
        {
            L.Add("JOINT LOAD");
            foreach (var it in jnt)
            {
                var sb = new StringBuilder();
                sb.Append(it.TargetId);
                if (it.WOrFx != 0) sb.Append(string.Format(ic, " FX {0:G6}", it.WOrFx));
                if (it.Fy != 0) sb.Append(string.Format(ic, " FY {0:G6}", it.Fy));
                if (it.Mz != 0) sb.Append(string.Format(ic, " MZ {0:G6}", it.Mz));
                L.Add(sb.ToString());
            }
        }
        return L;
    }

    private static void ValidateLineLengths(List<string> lines)
    {
        foreach (string ln in lines)
        {
            if (ln.Length > 72 && !ln.StartsWith('*'))
                throw new InvalidOperationException($"STAAD line exceeds 72 characters ({ln.Length}): '{ln}'");
        }
    }
}

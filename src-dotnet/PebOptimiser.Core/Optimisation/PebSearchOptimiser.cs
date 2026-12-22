using System.Collections.Concurrent;
using System.Diagnostics;
using PebOptimiser.Core.Model;

namespace PebOptimiser.Core.Optimisation;

public readonly record struct DesignSlot(string Template, string Key, int Index);

public sealed record PebOptimisationResult(
    PebDesign Design,
    PebEvaluationResult Evaluation,
    int FullEvaluations,
    int ScreenedEvaluations,
    double ElapsedSeconds);

/// <summary>
/// Multi-core native C# (.NET 10) discrete greedy weight optimiser for PEB gable frames.
/// Ports optimiser.py: Union-Find linked variables (h_joint, h_bf, h_zone, h_pl), six-section moment-envelope
/// re-knotting, shape projection, combination screening, Parallel.For neighbour scans (zero multiprocessing
/// serialization overhead), Repair -> Trim -> Shake -> final polish -> wider-flange uphill check.
/// </summary>
public static class PebSearchOptimiser
{
    private static readonly string[] SixTemplates = { "raf_ext", "raf_int" };
    private static readonly double[] SixDefaultKnots = { 0.0, 0.1, 0.2, 0.35, 0.55, 0.75, 1.0 };
    private const double ZoneFactor = 0.2;

    public static List<string> ActiveTemplates(PebOptimiserInput inp)
    {
        var mdl = new FrameModel(inp.BuildFrameInput(inp.Seed));
        var used = new HashSet<string> { "col_ext" };
        if (inp.Spans.Length > 1) used.Add("col_int");
        if (inp.Cranes.Count > 0) used.Add("bracket");
        foreach (var pc in mdl.Pieces)
            used.Add(PieceTemplate(pc).Template);
        string[] order = { "raf_ext", "raf_int", "raf_ss", "col_ext", "col_int", "bracket" };
        return order.Where(used.Contains).ToList();
    }

    public static (string Template, bool Mirrored) PieceTemplate(RoofPiece pc) => pc.Kind switch
    {
        "S-R" => (pc.IntA ? "raf_int" : "raf_ext", false),
        "R-S" => (pc.IntB ? "raf_int" : "raf_ext", true),
        "S-S" => ("raf_ss", false),
        _ => throw new ArgumentException($"Unsupported piece kind '{pc.Kind}'.")
    };

    public static List<((string Tpl, int Knot) A, (string Tpl, int Knot) B)> RafterJoints(PebOptimiserInput inp)
    {
        var pcs = new FrameModel(inp.BuildFrameInput(inp.Seed)).Pieces;
        var outList = new List<((string, int), (string, int))>();
        for (int i = 0; i < pcs.Count - 1; i++)
        {
            var (tp, mp) = PieceTemplate(pcs[i]);
            var (tq, mq) = PieceTemplate(pcs[i + 1]);
            outList.Add(((tp, mp ? 0 : -1), (tq, mq ? -1 : 0)));
        }
        return outList;
    }

    public static List<List<DesignSlot>> BuildLinkedVariables(PebOptimiserInput inp, IReadOnlyList<string> tpls, PebDesign shapeSource)
    {
        var slots = new List<DesignSlot>();
        foreach (string t in tpls)
        {
            var td = shapeSource.Templates[t];
            for (int i = 0; i < td.D.Length; i++) slots.Add(new DesignSlot(t, "D", i));
            for (int s = 0; s < td.Plates.Length; s++)
            {
                slots.Add(new DesignSlot(t, "tw", s));
                slots.Add(new DesignSlot(t, "bf", s));
                slots.Add(new DesignSlot(t, "tf", s));
            }
        }

        var parent = slots.ToDictionary(x => x, x => x);
        DesignSlot Find(DesignSlot x) { while (!parent[x].Equals(x)) x = parent[x]; return x; }
        void Link(DesignSlot a, DesignSlot b) { if (parent.ContainsKey(a) && parent.ContainsKey(b)) parent[Find(a)] = Find(b); }

        if (inp.Options.ConstantBf)
        {
            foreach (string t in tpls)
                for (int sg = 1; sg < shapeSource.Templates[t].Plates.Length; sg++)
                    Link(new DesignSlot(t, "bf", sg), new DesignSlot(t, "bf", 0));
        }

        foreach (string t in ActiveSixTemplates(inp, shapeSource, tpls))
        {
            Link(new DesignSlot(t, "D", 4), new DesignSlot(t, "D", 3));
            foreach (var (a, b) in new[] { (1, 0), (3, 2), (5, 4) })
                foreach (string key in new[] { "tw", "bf", "tf" })
                    Link(new DesignSlot(t, key, a), new DesignSlot(t, key, b));
        }

        foreach (var ((ta, ka), (tb, kb)) in RafterJoints(inp))
        {
            if (!tpls.Contains(ta) || !tpls.Contains(tb)) continue;
            int ia = ka < 0 ? shapeSource.Templates[ta].D.Length + ka : ka;
            int ib = kb < 0 ? shapeSource.Templates[tb].D.Length + kb : kb;
            Link(new DesignSlot(ta, "D", ia), new DesignSlot(tb, "D", ib));
            int sa = Math.Min(ia, shapeSource.Templates[ta].Plates.Length - 1);
            int sb = Math.Min(ib, shapeSource.Templates[tb].Plates.Length - 1);
            foreach (string key in new[] { "tw", "bf", "tf" })
                Link(new DesignSlot(ta, key, sa), new DesignSlot(tb, key, sb));
        }

        var groups = new Dictionary<DesignSlot, List<DesignSlot>>();
        foreach (var sl in slots)
        {
            var r = Find(sl);
            if (!groups.TryGetValue(r, out var g)) groups[r] = g = new List<DesignSlot>();
            g.Add(sl);
        }
        return groups.Values.ToList();
    }

    public static PebDesign ProjectShape(PebOptimiserInput inp, PebDesign d)
    {
        var six = ActiveSixTemplates(inp, d, d.Templates.Keys.ToList());
        if (six.Count == 0) return d;
        int top = six.Min(t => d.Templates[t].D[0]);
        foreach (string t in six)
        {
            int[] D = d.Templates[t].D;
            double[] s = d.Templates[t].Knots;
            D[6] = Math.Min(D[6], top);
            int m = Math.Min(Math.Min(D[3], D[4]), Math.Min(D[0], D[6]));
            D[3] = D[4] = m;
            D[2] = Math.Min(Math.Max(D[2], m), D[0]);
            D[1] = Math.Min(Math.Max(D[1], D[2]), D[0]);
            double line = m + (D[6] - m) * (s[5] - s[4]) / (s[6] - s[4]);
            int nextD = PebCatalogue.D.First(v => v >= line - 1e-9);
            D[5] = Math.Min(Math.Max(D[5], nextD), D[6]);
        }
        return d;
    }

    public static int[] Encode(PebDesign design, IReadOnlyList<List<DesignSlot>> vars)
    {
        var x = new int[vars.Count];
        for (int i = 0; i < vars.Count; i++)
        {
            var g = vars[i];
            int[] cat = PebCatalogue.ForKey(g[0].Key);
            int maxVal = g.Max(sl => ReadSlot(design, sl));
            x[i] = PebCatalogue.NearestIndex(cat, maxVal);
        }
        return x;
    }

    public static PebDesign Decode(PebOptimiserInput inp, IReadOnlyList<List<DesignSlot>> vars, int[] x, PebDesign shapeSource)
    {
        var d = new PebDesign();
        foreach (var g in vars)
            foreach (var sl in g)
                if (!d.Templates.ContainsKey(sl.Template))
                    d.Templates[sl.Template] = shapeSource.Templates[sl.Template].Clone();

        for (int i = 0; i < vars.Count; i++)
        {
            var g = vars[i];
            int val = PebCatalogue.ForKey(g[0].Key)[x[i]];
            foreach (var sl in g)
            {
                var td = d.Templates[sl.Template];
                if (sl.Key == "D") td.D[sl.Index] = val;
                else td.Plates[sl.Index][sl.Key == "tw" ? 0 : sl.Key == "bf" ? 1 : 2] = val;
            }
        }
        return ProjectShape(inp, d);
    }

    public static PebDesign ToSixSections(PebOptimiserInput inp, PebDesign design, PebEvaluationResult? eval = null, Action<string>? log = null)
    {
        var tp = SixTemplates.Where(t => design.Templates.ContainsKey(t)).ToList();
        if (!inp.Options.RafterSixSections || tp.Count == 0) return design;

        eval = (eval?.Model is not null && eval.UlsEndForces is not null) ? eval : PebEvaluator.Evaluate(inp, design, computeBuckling: false);
        var mdl = eval.Model ?? new FrameModel(inp.BuildFrameInput(design));
        var env = eval.Model is not null && eval.UlsEndForces is not null ? ComputeMomentEnvelope(mdl, eval.UlsEndForces) : new Dictionary<string, List<(double[] S, double[] M)>>();

        var result = design.Clone();
        foreach (string t in tp)
        {
            int n = mdl.Pieces.Where(pc => PieceTemplate(pc).Template == t)
                              .Select(pc => mdl.LineByName($"R{pc.Index}").NSub).Min();
            if (n < 6) { log?.Invoke($"  {t}: only {n} roof sub-members; six sections require >= 6, knots kept."); continue; }

            int[] knots = env.TryGetValue(t, out var curves)
                ? ComputeSixKnots(curves, n)
                : SpreadKnots(SixDefaultKnots.Select(f => (int)Math.Round(f * n)).ToArray());
            double[] sn = knots.Select(j => Math.Round((double)j / n, 6)).ToArray();

            var old = design.Templates[t];
            var newD = sn.Select(sx => PebCatalogue.D[PebCatalogue.NearestIndex(PebCatalogue.D, Interp1D(old.Knots, old.D, sx))]).ToArray();
            var newPlates = new int[sn.Length - 1][];
            for (int seg = 0; seg < sn.Length - 1; seg++)
            {
                double mid = 0.5 * (sn[seg] + sn[seg + 1]);
                int src = 0;
                for (int j = 0; j < old.Plates.Length; j++) if (old.Knots[j] <= mid) src = j;
                newPlates[seg] = (int[])old.Plates[src].Clone();
            }
            result.Templates[t] = new TemplateDesign { Knots = sn, D = newD, Plates = newPlates };
        }
        return result;
    }

    public static PebOptimisationResult Optimise(
        PebOptimiserInput inp,
        PebDesign? start = null,
        Action<string>? log = null,
        Func<bool>? stopCheck = null,
        int shakePasses = 1,
        int? maxParallelism = null)
    {
        inp.Validate();
        var sw = Stopwatch.StartNew();
        double limitSec = inp.Limits.TimeLimitMin > 0 ? inp.Limits.TimeLimitMin * 60.0 : 0.0;
        bool limitLogged = false;

        bool ShouldStop()
        {
            if (limitSec > 0 && sw.Elapsed.TotalSeconds > limitSec)
            {
                if (!limitLogged) { limitLogged = true; log?.Invoke($"Time limit {inp.Limits.TimeLimitMin:G} min reached."); }
                return true;
            }
            return stopCheck?.Invoke() ?? false;
        }

        var tpls = ActiveTemplates(inp);
        var seed = new PebDesign();
        foreach (string t in tpls)
            seed.Templates[t] = (start?.Templates.TryGetValue(t, out var st) == true ? st : inp.Seed.Templates[t]).Clone();

        bool six = inp.Options.RafterSixSections && tpls.Any(t => SixTemplates.Contains(t));
        if (six) seed = ToSixSections(inp, seed, log: log);

        int workers = maxParallelism ?? Math.Max(1, Environment.ProcessorCount - 1);
        var best = RunSearch(inp, seed, log, ShouldStop, shakePasses, workers);

        // Re-knot once if six-section moment envelope shifted
        if (six && !ShouldStop())
        {
            var d1 = ToSixSections(inp, best.Design, best.Evaluation, log);
            bool moved = SixTemplates.Any(t =>
                d1.Templates.ContainsKey(t) &&
                !d1.Templates[t].Knots.SequenceEqual(best.Design.Templates[t].Knots));
            if (moved)
            {
                log?.Invoke("Six-section knots moved with optimised moment envelope -> searching once more.");
                best = PickBest(best, RunSearch(inp, d1, log, ShouldStop, shakePasses, workers));
            }
        }

        // Wider exterior column flange uphill check (matches optimiser.py)
        if (shakePasses > 0 && !ShouldStop() && best.Evaluation.Ok &&
            inp.Options.ConstantBf && best.Design.Templates.ContainsKey("col_ext"))
        {
            var wider = best.Design.Clone();
            int curBf = wider.Templates["col_ext"].Plates[0][1];
            int nextBf = PebCatalogue.Bf.FirstOrDefault(b => b > curBf);
            if (nextBf > 0)
            {
                foreach (var pl in wider.Templates["col_ext"].Plates) pl[1] = nextBf;
                log?.Invoke($"Checking wider exterior column flange ({nextBf} mm) with fresh trim.");
                best = PickBest(best, RunSearch(inp, wider, log, ShouldStop, 0, workers));
            }
        }

        return best with { ElapsedSeconds = sw.Elapsed.TotalSeconds };
    }

    private sealed record EvalSummary(bool Ok, double Violation, double Cost, double Weight, double MaxRatio, HashSet<int>? Governing);

    private static PebOptimisationResult RunSearch(
        PebOptimiserInput inp, PebDesign start, Action<string>? log, Func<bool> stop, int shakePasses, int workers)
    {
        var sw = Stopwatch.StartNew();
        var tpls = start.Templates.Keys.ToList();
        var vars = BuildLinkedVariables(inp, tpls, start);

        int[] Canon(int[] y) => Encode(Decode(inp, vars, y, start), vars);
        int[] x = Canon(Encode(start, vars));

        var memo = new ConcurrentDictionary<string, EvalSummary>();
        var smemo = new ConcurrentDictionary<string, EvalSummary>();

        var mdl0 = new FrameModel(inp.BuildFrameInput(Decode(inp, vars, x, start)));
        var ulsAll = mdl0.Uls.Select(c => c.Lc).ToHashSet();
        bool screenOn = ulsAll.Count > 40 && inp.Options.ScreenCombos;
        var activeScreen = mdl0.Uls.Where(c => c.GravityOnly).Select(c => c.Lc).ToHashSet();
        int screenVer = 0;

        static string KeyOf(int[] y) => string.Join(',', y);

        void Learn(EvalSummary r)
        {
            if (r.Governing is null) return;
            bool added = false;
            foreach (int lc in r.Governing)
                if (ulsAll.Contains(lc) && activeScreen.Add(lc)) added = true;
            if (added) screenVer++;
        }

        EvalSummary[] EvalBatch(IReadOnlyList<int[]> xs, bool full = false)
        {
            bool scr = screenOn && !full;
            int verSnap = screenVer;
            HashSet<int>? onlySnap = scr ? new HashSet<int>(activeScreen) : null;

            var uniqueTodo = new List<(string RawKey, string StoreKey, int[] Vec)>();
            var seen = new HashSet<string>();
            foreach (var y in xs)
            {
                string rk = KeyOf(y);
                string sk = scr ? $"{verSnap}:{rk}" : rk;
                if (memo.ContainsKey(rk) || (scr && smemo.ContainsKey(sk))) continue;
                if (seen.Add(sk)) uniqueTodo.Add((rk, sk, y));
            }

            if (uniqueTodo.Count > 0)
            {
                var computed = new EvalSummary[uniqueTodo.Count];
                if (workers > 1 && uniqueTodo.Count > 1)
                {
                    Parallel.For(0, uniqueTodo.Count, new ParallelOptions { MaxDegreeOfParallelism = workers }, idx =>
                    {
                        var d = Decode(inp, vars, uniqueTodo[idx].Vec, start);
                        var ev = PebEvaluator.Evaluate(inp, d, onlySnap, computeBuckling: false);
                        computed[idx] = new EvalSummary(ev.Ok, ev.Violation, ev.CostKg, ev.WeightKg, ev.MaxRatio, scr ? null : ev.GoverningUlsCases);
                    });
                }
                else
                {
                    for (int idx = 0; idx < uniqueTodo.Count; idx++)
                    {
                        var d = Decode(inp, vars, uniqueTodo[idx].Vec, start);
                        var ev = PebEvaluator.Evaluate(inp, d, onlySnap, computeBuckling: false);
                        computed[idx] = new EvalSummary(ev.Ok, ev.Violation, ev.CostKg, ev.WeightKg, ev.MaxRatio, scr ? null : ev.GoverningUlsCases);
                    }
                }

                for (int idx = 0; idx < uniqueTodo.Count; idx++)
                {
                    if (!scr)
                    {
                        Learn(computed[idx]);
                        memo[uniqueTodo[idx].RawKey] = computed[idx];
                    }
                    else
                    {
                        smemo[uniqueTodo[idx].StoreKey] = computed[idx];
                    }
                }
            }

            var outArr = new EvalSummary[xs.Count];
            for (int i = 0; i < xs.Count; i++)
            {
                string rk = KeyOf(xs[i]);
                if (memo.TryGetValue(rk, out var fullVal)) outArr[i] = fullVal;
                else outArr[i] = smemo[$"{verSnap}:{rk}"];
            }
            return outArr;
        }

        EvalSummary EvalOne(int[] y) => EvalBatch(new[] { y }, full: true)[0];

        int[] Step(int[] cur, int idx, int delta)
        {
            var next = (int[])cur.Clone();
            next[idx] += delta;
            return Canon(next);
        }

        List<int[]> Ahead(int[] cur, int idx, int delta)
        {
            int maxSteps = Math.Max(1, workers);
            int catLen = PebCatalogue.ForKey(vars[idx][0].Key).Length;
            var list = new List<int[]>(maxSteps);
            int[] y = cur;
            while (list.Count < maxSteps && y[idx] + delta >= 0 && y[idx] + delta < catLen)
            {
                int[] z = Step(y, idx, delta);
                if ((z[idx] - y[idx]) * delta <= 0) break;
                list.Add(z);
                y = z;
            }
            return list;
        }

        (int[] X, EvalSummary R) Repair(int[] cur)
        {
            var r = EvalOne(cur);
            while (r.Violation > 0 && !stop())
            {
                var cands = Enumerable.Range(0, cur.Length)
                    .Where(i => cur[i] + 1 < PebCatalogue.ForKey(vars[i][0].Key).Length).ToList();
                var props = cands.Select(i => Step(cur, i, +1)).ToList();
                var ests = EvalBatch(props);

                double Score(EvalSummary ry) => (r.Violation - ry.Violation) / Math.Max(ry.Cost - r.Cost, 0.5);

                int bestIdx = -1;
                foreach (var item in cands.Zip(props, (i, p) => (i, p)).Zip(ests, (a, e) => (a.i, a.p, e)).OrderByDescending(t => Score(t.e)))
                {
                    if (Score(item.e) <= 0) break;
                    if (Score(EvalOne(item.p)) > 0) { bestIdx = item.i; break; }
                }
                if (bestIdx < 0) { log?.Invoke("  repair stuck: no single step reduces violation."); return (cur, r); }

                int[] y = Step(cur, bestIdx, +1);
                var ry = EvalOne(y);
                double bestScore = Score(ry);
                cur = y; r = ry;

                while (r.Violation > 0 && !stop())
                {
                    var ys = Ahead(cur, bestIdx, +1);
                    if (ys.Count == 0) break;
                    var batch = EvalBatch(ys, full: true);
                    int nOk = 0;
                    for (int k = 0; k < ys.Count; k++)
                    {
                        if (Score(batch[k]) < bestScore / 2.0) break;
                        cur = ys[k]; r = batch[k]; nOk++;
                    }
                    if (nOk < ys.Count) break;
                }
                log?.Invoke($"  repair  {r.Weight,8:F1} kg  max D/C {r.MaxRatio:F3}  viol {r.Violation:F3}");
            }
            return (cur, r);
        }

        (int[] X, EvalSummary R) Trim(int[] cur)
        {
            var r = EvalOne(cur);
            while (!stop())
            {
                var cands = Enumerable.Range(0, cur.Length).Where(i => cur[i] > 0).ToList();
                var props = cands.Select(i => Step(cur, i, -1)).ToList();
                var ests = EvalBatch(props);

                bool Cheaper(EvalSummary ry) => ry.Ok && ry.Cost < r.Cost - 1e-6;
                int bestIdx = -1;
                foreach (var item in cands.Zip(props, (i, p) => (i, p)).Zip(ests, (a, e) => (a.i, a.p, e)).OrderBy(t => t.e.Cost))
                {
                    if (Cheaper(item.e) && Cheaper(EvalOne(item.p))) { bestIdx = item.i; break; }
                }
                if (bestIdx < 0) break;

                cur = Step(cur, bestIdx, -1);
                r = EvalOne(cur);
                while (!stop())
                {
                    var ys = Ahead(cur, bestIdx, -1);
                    if (ys.Count == 0) break;
                    var batch = EvalBatch(ys, full: true);
                    int nOk = 0;
                    for (int k = 0; k < ys.Count; k++)
                    {
                        if (!Cheaper(batch[k])) break;
                        cur = ys[k]; r = batch[k]; nOk++;
                    }
                    if (nOk < ys.Count) break;
                }
                log?.Invoke($"  trim    {r.Weight,8:F1} kg  max D/C {r.MaxRatio:F3}  ({vars[bestIdx][0].Template} {vars[bestIdx][0].Key}{vars[bestIdx][0].Index})");
            }
            return (cur, r);
        }

        log?.Invoke($"variables: {vars.Count} over {string.Join(", ", tpls)}; {workers} thread(s)");
        EvalOne(x);
        (x, var rCur) = Repair(x);
        (x, rCur) = Trim(x);

        for (int pass = 0; pass < shakePasses; pass++)
        {
            bool improved = false;
            for (int i = 0; i < x.Length; i++)
            {
                if (x[i] == 0 || !rCur.Ok || stop()) continue;
                var (y, ry) = Repair(Step(x, i, -1));
                if (ry.Ok && ry.Cost < rCur.Cost - 0.5)
                {
                    (x, rCur) = Trim(y);
                    improved = true;
                    log?.Invoke($"  shake   {rCur.Weight,8:F1} kg  ({vars[i][0].Template} {vars[i][0].Key}{vars[i][0].Index} down)");
                }
            }
            if (!improved) break;
        }

        // Best incumbent from full memo + final unscreened single-step polish
        string bestKey = memo.OrderBy(kv => kv.Value.Ok ? 0 : 1).ThenBy(kv => kv.Value.Violation).ThenBy(kv => kv.Value.Cost).First().Key;
        x = bestKey.Split(',').Select(int.Parse).ToArray();
        while (EvalOne(x).Ok && !stop())
        {
            var ys = Enumerable.Range(0, x.Length).Where(i => x[i] > 0).Select(i => Step(x, i, -1)).ToList();
            if (ys.Count == 0) break;
            double curCost = memo[KeyOf(x)].Cost;
            var checks = EvalBatch(ys, full: true);
            int pick = -1; double pickCost = curCost - 1e-6;
            for (int i = 0; i < ys.Count; i++)
                if (checks[i].Ok && checks[i].Cost < pickCost) { pickCost = checks[i].Cost; pick = i; }
            if (pick < 0) break;
            x = ys[pick];
        }

        var finalDesign = Decode(inp, vars, x, start);
        var finalEval = PebEvaluator.Evaluate(inp, finalDesign, computeBuckling: true);
        if (finalEval.Error is not null) throw new InvalidOperationException(finalEval.Error);

        log?.Invoke($"done: {finalEval.WeightKg:F1} kg, max D/C {finalEval.MaxRatio:F3}, lambda_cr {finalEval.LamCrGravity:F2}, {memo.Count} full + {smemo.Count} screened evals in {sw.Elapsed.TotalSeconds:F2} s");
        return new PebOptimisationResult(finalDesign, finalEval, memo.Count, smemo.Count, sw.Elapsed.TotalSeconds);
    }

    private static PebOptimisationResult PickBest(PebOptimisationResult a, PebOptimisationResult b)
    {
        bool bBetter = (b.Evaluation.Ok && !a.Evaluation.Ok)
            || (b.Evaluation.Ok == a.Evaluation.Ok && (b.Evaluation.Violation < a.Evaluation.Violation - 1e-9
                || (Math.Abs(b.Evaluation.Violation - a.Evaluation.Violation) <= 1e-9 && b.Evaluation.CostKg < a.Evaluation.CostKg)));
        var win = bBetter ? b : a;
        return win with { FullEvaluations = a.FullEvaluations + b.FullEvaluations, ScreenedEvaluations = a.ScreenedEvaluations + b.ScreenedEvaluations };
    }

    private static List<string> ActiveSixTemplates(PebOptimiserInput inp, PebDesign d, IReadOnlyList<string> tpls) =>
        SixTemplates.Where(t => inp.Options.RafterSixSections && tpls.Contains(t) && d.Templates.TryGetValue(t, out var td) && td.D.Length == 7).ToList();

    private static int ReadSlot(PebDesign d, DesignSlot sl) =>
        sl.Key == "D" ? d.Templates[sl.Template].D[sl.Index] : d.Templates[sl.Template].Plates[sl.Index][sl.Key == "tw" ? 0 : sl.Key == "bf" ? 1 : 2];

    private static Dictionary<string, List<(double[] S, double[] M)>> ComputeMomentEnvelope(FrameModel mdl, Dictionary<int, double[][]> ends)
    {
        var outMap = new Dictionary<string, List<(double[], double[])>>();
        var memIdx = mdl.Members.Select((m, i) => (m.Id, i)).ToDictionary(x => x.Id, x => x.i);
        double[] fs = new double[6], fe = new double[6];

        foreach (var pc in mdl.Pieces)
        {
            var (tpl, mir) = PieceTemplate(pc);
            var ln = mdl.LineByName($"R{pc.Index}");
            var env = new double[ln.NSub + 1];
            foreach (int mid in ln.MemberIds)
            {
                var m = mdl.MemberById[mid];
                int idx = memIdx[mid];
                foreach (var eArr in ends.Values)
                {
                    var mf = eArr[idx];
                    fs[0] = mf[0]; fs[1] = mf[1]; fs[5] = mf[2];
                    fe[0] = mf[3]; fe[1] = mf[4]; fe[5] = mf[5];
                    var (s1, s2) = FrameModel.EndForcesToStations(m, fs, fe);
                    env[s1.StationJ] = Math.Max(env[s1.StationJ], Math.Abs(s1.MIc));
                    env[s2.StationJ] = Math.Max(env[s2.StationJ], Math.Abs(s2.MIc));
                }
            }
            var sf = ln.Stations.Select(st => st.SFrac).ToArray();
            if (!outMap.TryGetValue(tpl, out var list)) outMap[tpl] = list = new List<(double[], double[])>();
            list.Add(mir
                ? (sf.Reverse().Select(v => 1.0 - v).ToArray(), env.Reverse().ToArray())
                : (sf, env));
        }
        return outMap;
    }

    private static int[] ComputeSixKnots(List<(double[] S, double[] M)> curves, int n)
    {
        var g = Enumerable.Range(0, n + 1).Select(i => (double)i / n).ToArray();
        var M = new double[n + 1];
        for (int i = 0; i <= n; i++)
            M[i] = curves.Max(c => Interp1D(c.S, c.M, g[i]));
        int jz = 0;
        for (int i = 1; i <= n; i++) if (M[i] < M[jz]) jz = i;
        double thr = M[jz] + ZoneFactor * (Math.Max(M[0], M[n]) - M[jz]);
        int a = jz, b = jz;
        while (a > 0 && M[a - 1] <= thr) a--;
        while (b < n && M[b + 1] <= thr) b++;
        double drop = M[0] - M[a];
        int k1 = Enumerable.Range(0, a + 1).First(j => M[j] <= M[0] - drop / 3.0);
        int k2 = Enumerable.Range(0, a + 1).First(j => M[j] <= M[0] - 2.0 * drop / 3.0);
        int k5 = Enumerable.Range(b, n - b + 1).First(j => M[j] >= 0.5 * (M[b] + M[n]));
        return SpreadKnots(new[] { 0, k1, k2, a, b, k5, n });
    }

    private static int[] SpreadKnots(int[] k)
    {
        var res = (int[])k.Clone();
        for (int i = 1; i < res.Length - 1; i++) res[i] = Math.Max(res[i], res[i - 1] + 1);
        for (int i = res.Length - 2; i > 0; i--) res[i] = Math.Min(res[i], res[i + 1] - 1);
        return res;
    }

    private static double Interp1D(double[] xs, double[] ys, double x)
    {
        if (x <= xs[0]) return ys[0];
        if (x >= xs[^1]) return ys[^1];
        for (int i = 0; i < xs.Length - 1; i++)
            if (x >= xs[i] && x <= xs[i + 1])
                return ys[i] + (ys[i + 1] - ys[i]) * (x - xs[i]) / (xs[i + 1] - xs[i]);
        return ys[^1];
    }

    private static double Interp1D(double[] xs, int[] ys, double x) => Interp1D(xs, ys.Select(v => (double)v).ToArray(), x);
}

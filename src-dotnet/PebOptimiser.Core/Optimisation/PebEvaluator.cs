using PebOptimiser.Core.Model;
using PebOptimiser.Core.Solver;

namespace PebOptimiser.Core.Optimisation;

public sealed record CheckRow(
    string Line, int MemberId, double StationJ, int DepthMm, string Check,
    double Ratio, double Limit, int LoadCase, double N, double V, double M, int StiffK = 0);

public sealed record PebEvaluationResult(
    bool Ok,
    double WeightKg,
    double CostKg,
    double MaxRatio,
    double Violation,
    double LamCrGravity,
    string? Error,
    List<CheckRow> Rows,
    Dictionary<int, double> WeldedLx,
    Dictionary<int, int> StiffenerLayout,
    int StiffenerCount,
    double StiffenerMassKg,
    FrameModel? Model,
    Dictionary<int, double[][]>? UlsEndForces,
    HashSet<int> GoverningUlsCases);

/// <summary>
/// Full PEB structural evaluation engine: builds FrameModel, runs banded P-Delta + SLS + elastic buckling,
/// interpolates quadratic UDL moment peaks and flange-only discontinuity stations, evaluates IS 800 checks,
/// purlin web bearing/buckling, optional stiffeners, SLS deflection/drift, and six-section taper limits.
/// </summary>
public static class PebEvaluator
{
    private static readonly int[] KStiffOptions = { 1, 2, 3 };

    public static PebEvaluationResult Evaluate(
        PebOptimiserInput inp, PebDesign design,
        IReadOnlySet<int>? onlyUls = null, bool computeBuckling = true)
    {
        FrameModel mdl;
        try
        {
            inp.Validate();
            mdl = new FrameModel(inp.BuildFrameInput(design));
        }
        catch (Exception ex)
        {
            return Fail(ex.Message);
        }

        var fe = new LinearFrame2D(mdl, shear: true);
        var analysis = fe.RunPDeltaAndSls(onlyUls, computeBuckling);
        if (!analysis.Success)
            return Fail(analysis.Error ?? "Analysis failed.");

        double target = inp.Limits.DcTarget;
        double fy = inp.FyMpa;
        double eps = Math.Sqrt(250.0 / fy);
        bool sw = inp.Options.SlenderWeb;
        bool stOn = inp.Options.Stiffeners;

        var ulsList = onlyUls is null ? mdl.Uls : mdl.Uls.Where(c => onlyUls.Contains(c.Lc)).ToList();
        var ulsLcSet = ulsList.Select(c => c.Lc).ToHashSet();
        var ls = mdl.ComputeRestraintLengths(inp.FlyEvery);

        var rows = new List<CheckRow>(mdl.Members.Count * 3);
        var weldedLx = new Dictionary<int, double>(mdl.Members.Count);
        var stiffLayout = new Dictionary<int, int>(mdl.Members.Count);
        var stiffMassByKey = new Dictionary<(string Line, double Pos), double>();

        // 1. Station checks per sub-member (with taper midpoint, flange-only threshold, quadratic UDL peak)
        for (int mi = 0; mi < mdl.Members.Count; mi++)
        {
            var m = mdl.Members[mi];
            var ln = mdl.Lines[m.LineIndex];
            bool sway = ln.Type == "col";
            var (lIn, lOut, lY, lZ) = ls[m.Id];

            var pts = new List<(double StationJ, double N, double V, double M, int Lc)>(ulsList.Count * 4);
            var endPts = new List<(double N0, double V0, double M0, double N1, double V1, double M1, int Lc)>(ulsList.Count);
            double[] fStart6 = new double[6], fEnd6 = new double[6];

            foreach (var c in ulsList)
            {
                double[] mf = analysis.UlsEndForces[c.Lc][mi];
                fStart6[0] = mf[0]; fStart6[1] = mf[1]; fStart6[5] = mf[2];
                fEnd6[0] = mf[3]; fEnd6[1] = mf[4]; fEnd6[5] = mf[5];
                var (st, en) = FrameModel.EndForcesToStations(m, fStart6, fEnd6);
                pts.Add((st.StationJ, st.NComp, st.VLocal, st.MIc, c.Lc));
                pts.Add((en.StationJ, en.NComp, en.VLocal, en.MIc, c.Lc));
                endPts.Add((st.NComp, st.VLocal, st.MIc, en.NComp, en.VLocal, en.MIc, c.Lc));

                // Pure axial Table 2 check (whole load case without bending/shear)
                if (Math.Max(st.NComp, en.NComp) > 1e-7 &&
                    Math.Max(Math.Max(Math.Abs(st.VLocal), Math.Abs(en.VLocal)), Math.Max(Math.Abs(st.MIc), Math.Abs(en.MIc))) <= 1e-7)
                {
                    double dMax = Math.Max(m.Da, m.Db);
                    double axialVal = (dMax - m.Plates.TfIn - m.Plates.TfOut) / (m.Plates.Tw * 42.0 * eps);
                    if (axialVal > 1.0)
                    {
                        rows.Add(new CheckRow(m.LineName, m.Id, m.J + (m.Db > m.Da ? 1 : 0), (int)Math.Round(dMax * 1000),
                            "axial web Table 2", axialVal, target, c.Lc, Math.Max(st.NComp, en.NComp), 0.0, 0.0));
                    }
                }
            }

            // Build check stations along sub-member: ends + midpoint + flange-only discontinuity + UDL peaks
            var depths = new Dictionary<double, double> { [m.J] = m.Da, [m.J + 1] = m.Db };
            if (Math.Abs(m.Da - m.Db) > 1e-12)
                depths[m.J + 0.5] = 0.5 * (m.Da + m.Db);

            double foDepth = m.Plates.TfIn + m.Plates.TfOut + 67.0 * eps * m.Plates.Tw;
            double dLo = Math.Min(m.Da, m.Db), dHi = Math.Max(m.Da, m.Db);
            if (dLo <= foDepth && foDepth < dHi)
            {
                double deep = double.BitIncrement(foDepth);
                double stPos = m.J + (deep - m.Da) / (m.Db - m.Da);
                if (stPos > m.J && stPos < m.J + 1) depths[stPos] = deep;
            }
            var fixedStations = depths.Keys.Where(z => z > m.J && z < m.J + 1).ToList();

            foreach (var (n0, v0, m0, n1, v1, m1, lc) in endPts)
            {
                double kQuad = m.SignIc * m.Length * (v0 - v1) / 2.0;
                double? peakZ = null;
                if (Math.Abs(m1 - m0) < Math.Abs(kQuad))
                {
                    double peak = 0.5 + (m1 - m0) / (2.0 * kQuad);
                    double z = m.J + (m.Reversed ? 1.0 - peak : peak);
                    if (z > m.J && z < m.J + 1 && !depths.ContainsKey(z))
                    {
                        depths[z] = m.Da + (z - m.J) * (m.Db - m.Da);
                        peakZ = z;
                    }
                }
                void AddInterp(double z)
                {
                    double t = z - m.J;
                    if (m.Reversed) t = 1.0 - t;
                    pts.Add((z, n0 + t * (n1 - n0), v0 + t * (v1 - v0), m0 + t * (m1 - m0) + kQuad * t * (1.0 - t), lc));
                }
                foreach (double z in fixedStations) AddInterp(z);
                if (peakZ.HasValue) AddInterp(peakZ.Value);
            }

            // Try k=0 (unstiffened), then optionally k=1,2,3 stiffened panels
            int[] kCands = stOn ? new[] { 0, 1, 2, 3 } : new[] { 0 };
            Dictionary<double, CheckRow>? bestWorst = null;
            double bestMax = double.PositiveInfinity;
            double bestLx = lIn;
            int bestK = 0;
            double bestStiffSingleMass = 0.0;

            foreach (int k in kCands)
            {
                double? cSpace = k > 0 ? m.Length / k : null;
                double dWebMax = Math.Max(m.Da, m.Db) - m.Plates.TfIn - m.Plates.TfOut;
                double singleStiffMass = 0.0;
                if (k > 0)
                {
                    var stDesign = DesignIntermediateStiffener(dWebMax, m.Plates.Tw, Math.Min(m.Plates.BfIn, m.Plates.BfOut), fy, cSpace!.Value);
                    if (stDesign is null) continue;
                    singleStiffMass = stDesign.Value.MassKg;
                }

                var capsByStation = new Dictionary<double, Is800Engine.StationCapacities2007>(depths.Count);
                foreach (var (z, D) in depths)
                    capsByStation[z] = Is800Engine.ComputeCapacities2007(D, m.Plates, fy, lIn, lOut, lY, lZ, sw, cSpace, sway);

                var worst = new Dictionary<double, CheckRow>(depths.Count);
                double peakLtb = -1.0;
                double lxCand = lIn;

                foreach (var (z, nVal, vVal, mVal, lc) in pts)
                {
                    var cap = capsByStation[z];
                    var r = Is800Engine.EvaluateRatios2007(in cap, nVal, vVal, mVal);
                    double ltb = Math.Max(r.BucklingY, Math.Max(r.BucklingZ, r.Linear));
                    if (ltb > peakLtb) { peakLtb = ltb; lxCand = mVal >= 0 ? lIn : lOut; }

                    var (chkName, maxR) = MaxCheck(r);
                    if (!worst.TryGetValue(z, out var cur) || maxR > cur.Ratio)
                    {
                        worst[z] = new CheckRow(m.LineName, m.Id, z, (int)Math.Round(depths[z] * 1000),
                            chkName, maxR, target, lc, nVal, vVal, mVal, k);
                    }
                }

                double mx = worst.Values.Max(w => w.Ratio);
                if (bestWorst is null || mx < bestMax - 1e-9)
                {
                    bestWorst = worst;
                    bestMax = mx;
                    bestLx = lxCand;
                    bestK = k;
                    bestStiffSingleMass = singleStiffMass;
                }
                if (mx <= target) break;
            }

            if (bestWorst is null) return Fail($"No valid section/stiffener check for member {m.Id}.");
            rows.AddRange(bestWorst.Values);
            weldedLx[m.Id] = bestLx;
            stiffLayout[m.Id] = bestK;

            if (bestK > 0)
            {
                for (int si = 0; si <= bestK; si++)
                {
                    var key = (m.LineName, Math.Round(m.J + (double)si / bestK, 4));
                    if (!stiffMassByKey.TryGetValue(key, out double prev) || bestStiffSingleMass > prev)
                        stiffMassByKey[key] = bestStiffSingleMass;
                }
            }
        }

        // 2. Purlin local web bearing & buckling (IS 800 Cl. 8.7.3.1 / 8.7.4)
        double b1 = inp.PurlinB1Mm / 1000.0;
        double keff = inp.PurlinWebKl;
        var purlinReac = mdl.ComputePurlinReactions();
        foreach (var ((lineName, stJ), primForces) in purlinReac)
        {
            double pIn = 0.0, pOut = 0.0;
            int lcIn = 0, lcOut = 0;
            foreach (var c in mdl.Uls)
            {
                double q = 0.0;
                foreach (var (lc, fac) in c.Pairs)
                    if (primForces.TryGetValue(lc, out double pv)) q += fac * pv;
                if (-q > pIn) { pIn = -q; lcIn = c.Lc; }
                if (q > pOut) { pOut = q; lcOut = c.Lc; }
            }
            if (stiffMassByKey.ContainsKey((lineName, stJ))) continue;
            var ln = mdl.LineByName(lineName);
            double D = ln.Stations[stJ].DepthM;
            double worstRatio = -1.0;
            string worstChk = "";
            int worstLc = 0, worstMid = 0;
            foreach (int jj in new[] { stJ - 1, stJ })
            {
                var mm = mdl.MemberById[ln.MemberIds[jj]];
                var (fw, fcdw) = WebPointLoad(D, D - mm.Plates.TfIn - mm.Plates.TfOut, mm.Plates.Tw, mm.Plates.TfOut, fy, b1, keff);
                double rBear = Math.Max(pIn, pOut) / fw;
                double rBuck = pIn / fcdw;
                if (rBear > worstRatio) { worstRatio = rBear; worstChk = "web bearing 8.7.4"; worstLc = pIn >= pOut ? lcIn : lcOut; worstMid = mm.Id; }
                if (rBuck > worstRatio) { worstRatio = rBuck; worstChk = "web buckling 8.7.3.1"; worstLc = lcIn; worstMid = mm.Id; }
            }
            rows.Add(new CheckRow(lineName, worstMid, stJ, (int)Math.Round(D * 1000), worstChk,
                worstRatio, target, worstLc, pIn >= pOut ? pIn : -pOut, 0.0, 0.0));
        }

        // 3. Serviceability (SLS: rafter deflection L/180, eave drift H/150, crane drift & rail spread)
        double[] X = mdl.ColumnX();
        int[] tops = Enumerable.Range(0, X.Length).Select(c => mdl.ColTopNode(c)).ToArray();
        var llSet = mdl.LcLl.ToHashSet();
        var wlSet = mdl.LcWl.ToHashSet();
        var clSet = mdl.LcCl.ToHashSet();
        var slsBest = new Dictionary<string, CheckRow>();

        foreach (var c in mdl.Sls)
        {
            var lcs = c.Pairs.Select(p => p.Lc).ToHashSet();
            var U = analysis.SlsDisplacements[c.Lc];
            if (inp.DesignCode == "2026" || lcs.IsSubsetOf(llSet))
            {
                foreach (var ln in mdl.Lines.Where(l => l.Type == "raf"))
                {
                    int sp = ln.Span!.Value;
                    double xa = X[sp], xb = X[sp + 1];
                    double ua = U[tops[sp]].Uy, ub = U[tops[sp + 1]].Uy;
                    foreach (var st in ln.Stations)
                    {
                        double rel = U[st.NodeId].Uy - (ua + (ub - ua) * (st.X - xa) / (xb - xa));
                        double r = Math.Abs(rel) / ((xb - xa) / inp.Limits.RafterDefl);
                        string key = $"span {sp + 1}";
                        if (!slsBest.TryGetValue(key, out var cur) || r > cur.Ratio)
                            slsBest[key] = new CheckRow(key, 0, st.J, 0, $"deflection L/{inp.Limits.RafterDefl:G}", r, 1.0, c.Lc, 0, 0, 1000.0 * rel);
                    }
                }
            }
            if (lcs.IsSubsetOf(wlSet))
            {
                for (int ci = 0; ci < tops.Length; ci++)
                {
                    double ux = U[tops[ci]].Ux;
                    double r = Math.Abs(ux) / (mdl.Nodes[tops[ci]].Y / inp.Limits.EaveDrift);
                    string key = $"C{ci}";
                    if (!slsBest.TryGetValue(key, out var cur) || r > cur.Ratio)
                        slsBest[key] = new CheckRow(key, 0, 0, 0, $"drift H/{inp.Limits.EaveDrift:G}", r, 1.0, c.Lc, 0, 0, 1000.0 * ux);
                }
            }
            else if (lcs.Overlaps(clSet))
            {
                foreach (var ci in mdl.CraneInfo)
                {
                    double uL = U[ci.Tips.Left].Ux, uR = U[ci.Tips.Right].Ux;
                    void Track(string k, double val, double lim, string chk)
                    {
                        double r = Math.Abs(val) / lim;
                        if (!slsBest.TryGetValue(k, out var cur) || r > cur.Ratio)
                            slsBest[k] = new CheckRow(k, 0, 0, 0, chk, r, 1.0, c.Lc, 0, 0, 1000.0 * val);
                    }
                    Track($"K{ci.CraneIndex + 1}L", uL, ci.RailHeight / inp.Limits.CraneDrift, $"crane drift H/{inp.Limits.CraneDrift:G}");
                    Track($"K{ci.CraneIndex + 1}R", uR, ci.RailHeight / inp.Limits.CraneDrift, $"crane drift H/{inp.Limits.CraneDrift:G}");
                    Track($"K{ci.CraneIndex + 1}gauge", uR - uL, inp.Limits.RailSpreadMm / 1000.0, $"rail spread {inp.Limits.RailSpreadMm:G}mm");
                }
            }
        }
        rows.AddRange(slsBest.Values);

        // 4. Six-section gradual taper limit
        if (inp.Options.RafterSixSections && inp.Limits.TaperMaxMmPerM > 0)
        {
            foreach (var ln in mdl.Lines.Where(l => l.Type == "raf" && l.Knots.Count == 7))
            {
                int skip = ln.Kind == "S-R" ? 0 : 5;
                for (int i = 0; i < 6; i++)
                {
                    if (i == skip) continue;
                    var a = ln.Knots[i];
                    var b = ln.Knots[i + 1];
                    double sl = Math.Abs(b.DepthM - a.DepthM) * 1000.0 / (b.S - a.S);
                    rows.Add(new CheckRow(ln.Name, 0, a.J, (int)Math.Round(1000 * Math.Max(a.DepthM, b.DepthM)),
                        $"taper {inp.Limits.TaperMaxMmPerM:G}mm/m", sl / inp.Limits.TaperMaxMmPerM, 1.0, 0, 0, 0, sl));
                }
            }
        }

        if (rows.Count == 0 || rows.Any(r => !double.IsFinite(r.Ratio)))
            return Fail("Missing or non-finite design ratios.");

        double stiffMass = stiffMassByKey.Values.Sum();
        int stiffCount = stiffMassByKey.Count;
        double steelWeight = mdl.SteelWeightByLine().Values.Sum() + stiffMass;
        double cost = steelWeight + inp.Options.StiffenerPenaltyKg * stiffCount;
        double viol = rows.Sum(r => Math.Max(0.0, r.Ratio - r.Limit));
        double maxRatio = rows.Max(r => r.Ratio);
        double lamGrav = mdl.Uls
            .Where(c => c.GravityOnly && analysis.BucklingLambdaCr.ContainsKey(c.Lc))
            .Select(c => analysis.BucklingLambdaCr[c.Lc])
            .DefaultIfEmpty(double.PositiveInfinity)
            .Min();

        var gov = new HashSet<int>();
        var interiorBest = new Dictionary<int, CheckRow>();
        foreach (var r in rows)
        {
            if (!ulsLcSet.Contains(r.LoadCase)) continue;
            if (Math.Abs(r.StationJ - Math.Round(r.StationJ)) < 1e-9)
                gov.Add(r.LoadCase);
            else if (!interiorBest.TryGetValue(r.MemberId, out var prev) || r.Ratio > prev.Ratio)
                interiorBest[r.MemberId] = r;
        }
        foreach (var r in interiorBest.Values) gov.Add(r.LoadCase);

        return new PebEvaluationResult(
            Ok: viol <= 0.0,
            WeightKg: steelWeight,
            CostKg: cost,
            MaxRatio: maxRatio,
            Violation: viol,
            LamCrGravity: lamGrav,
            Error: null,
            Rows: rows,
            WeldedLx: weldedLx,
            StiffenerLayout: stiffLayout,
            StiffenerCount: stiffCount,
            StiffenerMassKg: stiffMass,
            Model: mdl,
            UlsEndForces: analysis.UlsEndForces,
            GoverningUlsCases: gov);
    }

    private static (string Name, double Value) MaxCheck(Is800Engine.StationRatios2007 r)
    {
        string bestName = "cls"; double best = r.Cls;
        if (r.Shear > best) { best = r.Shear; bestName = "shear"; }
        if (r.Section > best) { best = r.Section; bestName = "section"; }
        if (r.Bending > best) { best = r.Bending; bestName = "bending"; }
        if (r.Linear > best) { best = r.Linear; bestName = "linear"; }
        if (r.BucklingY > best) { best = r.BucklingY; bestName = "buckling_y"; }
        if (r.BucklingZ > best) { best = r.BucklingZ; bestName = "buckling_z"; }
        return (bestName, best);
    }

    private static (double Fw, double Fcdw) WebPointLoad(double D, double d, double tw, double tf, double fyMpa, double b1, double kEff)
    {
        double f = fyMpa * 1000.0;
        double lam = Math.Sqrt(f / (Math.PI * Math.PI * SteelConstants.ESteel)) * kEff * d / (tw / Math.Sqrt(12.0));
        double fw = (b1 + 5.0 * tf) * tw * f / Is800Engine.Gm0;
        double fcdw = Is800Engine.Chi(lam, Is800Engine.AlphaC) * (b1 + D) * tw * f / Is800Engine.Gm0;
        return (fw, fcdw);
    }

    private static (double Ts, double Bs, double MassKg)? DesignIntermediateStiffener(double d, double tw, double bf, double fyMpa, double c)
    {
        double eps = Math.Sqrt(250.0 / fyMpa);
        double isMin = c / d >= Math.Sqrt(2.0) ? 0.75 * d * tw * tw * tw : 1.5 * d * d * d * tw * tw * tw / (c * c);
        foreach (double ts in PebCatalogue.StiffenerT)
        {
            double bs = Math.Min((bf - tw) / 2.0, 20.0 * ts * eps);
            double bc = Math.Min(bs, 14.0 * ts * eps);
            double isVal = ts * bc * bc * bc / 3.0;
            if (isVal >= isMin)
                return (ts, bs, ts * bs * d * SteelConstants.RhoSteel);
        }
        return null;
    }

    private static PebEvaluationResult Fail(string msg) => new(
        false, 1e9, 1e9, 99.0, 1e6, double.PositiveInfinity, msg,
        new List<CheckRow>(), new Dictionary<int, double>(), new Dictionary<int, int>(),
        0, 0.0, null, null, new HashSet<int>());
}

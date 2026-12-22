namespace PebOptimiser.Core.Model;

/// <summary>
/// Parametric 2D multi-span pitched-roof PEB portal frame model.
/// Exact native C# (.NET 10) port of peb_frame_model.FrameModel (STAAD PLANE XY, METER-KN, TR G.4.3 / TR.20.3).
/// </summary>
public sealed class FrameModel
{
    public static readonly LoadRule[] UlsRules2007 =
    {
        new("1.5(D+L)",               1.5, 1.5, 1.5, 0.0, 0.0,  Notional: true,  LlMode: "patterns"),
        new("1.2(D+L)+0.6W",          1.2, 1.2, 1.2, 0.6, 0.0,  Notional: false, LlMode: "ALL"),
        new("1.2(D+L+W)",             1.2, 1.2, 1.2, 1.2, 0.0,  Notional: false, LlMode: "ALL"),
        new("1.5(D+W)",               1.5, 1.5, 0.0, 1.5, 0.0,  Notional: false, LlMode: null),
        new("0.9D+1.5W",              0.9, 0.0, 0.0, 1.5, 0.0,  Notional: false, LlMode: null),
        new("1.5(D+L)+1.05CL",        1.5, 1.5, 1.5, 0.0, 1.05, Notional: false, LlMode: "ALL"),
        new("1.5(D+CL)+1.05L",        1.5, 1.5, 1.05,0.0, 1.5,  Notional: false, LlMode: "ALL"),
        new("1.2(D+L)+1.05CL+0.6W",   1.2, 1.2, 1.2, 0.6, 1.05, Notional: false, LlMode: "ALL"),
        new("1.2(D+CL)+1.05L+0.6W",   1.2, 1.2, 1.05,0.6, 1.2,  Notional: false, LlMode: "ALL"),
        new("1.2(D+L+W)+0.53CL",      1.2, 1.2, 1.2, 1.2, 0.53, Notional: false, LlMode: "ALL"),
        new("1.2(D+CL+W)+0.53L",      1.2, 1.2, 0.53,1.2, 1.2,  Notional: false, LlMode: "ALL"),
    };

    public static readonly LoadRule[] SlsRules2007 =
    {
        new("L",            0.0, 0.0, 1.0, 0.0, 0.0, Notional: false, LlMode: "patterns"),
        new("W",            0.0, 0.0, 0.0, 1.0, 0.0, Notional: false, LlMode: null),
        new("D+L",          1.0, 1.0, 1.0, 0.0, 0.0, Notional: false, LlMode: "ALL"),
        new("D+0.8L+0.8W",  1.0, 1.0, 0.8, 0.8, 0.0, Notional: false, LlMode: "ALL"),
        new("CL",           0.0, 0.0, 0.0, 0.0, 1.0, Notional: false, LlMode: null),
        new("0.8(CL+W)",    0.0, 0.0, 0.0, 0.8, 0.8, Notional: false, LlMode: null),
    };

    public FrameInput Input { get; }
    public List<string> Warnings { get; } = new();
    public Dictionary<int, (double X, double Y)> Nodes { get; } = new();
    private readonly Dictionary<(long XKey, long YKey), int> _nodeKey = new();
    public List<MemberLine> Lines { get; } = new();
    public List<FrameMember> Members { get; } = new();
    public Dictionary<int, FrameMember> MemberById { get; } = new();
    public Dictionary<int, string> Supports { get; } = new();
    public List<(int MemberId, string End)> Releases { get; } = new();
    public List<RoofPiece> Pieces { get; private set; } = new();
    public List<MemberLine> Brackets { get; } = new();
    public List<CraneRuntimeInfo> CraneInfo { get; } = new();

    public Dictionary<int, LoadCaseDef> Cases { get; } = new();
    public List<int> LcLl { get; } = new();
    public List<int> LcWl { get; } = new();
    public List<int> LcCl { get; } = new();
    public List<int> LcNl { get; } = new();
    public Dictionary<int, VirtualCaseInfo> VirtualCases { get; } = new();
    public List<LoadCombo> Uls { get; private set; } = new();
    public List<LoadCombo> Sls { get; private set; } = new();

    public FrameModel(FrameInput input)
    {
        Input = input;
        Build();
    }

    public double[] ColumnX()
    {
        var xs = new double[Input.Spans.Length + 1];
        xs[0] = 0.0;
        for (int i = 0; i < Input.Spans.Length; i++)
            xs[i + 1] = xs[i] + Input.Spans[i];
        return xs;
    }

    public double YRoof(double x)
    {
        double[] X = ColumnX();
        if (Input.Roof == "multigable")
        {
            for (int j = 0; j < Input.Spans.Length; j++)
            {
                if (x >= X[j] - SteelConstants.Tol && x <= X[j + 1] + SteelConstants.Tol)
                    return Input.EaveHeight + Input.Slope * Math.Min(x - X[j], X[j + 1] - x);
            }
        }
        if (Input.Roof == "single_ridge")
        {
            double W = X[^1];
            return Input.EaveHeight + Input.Slope * Math.Min(x, W - x);
        }
        throw new ArgumentException($"roof must be 'multigable' or 'single_ridge', got '{Input.Roof}'.");
    }

    public MemberLine LineByName(string name) => Lines.First(l => l.Name == name);
    public int ColTopNode(int c) => LineByName($"C{c}").Stations[^1].NodeId;

    public SectionProps MemberProps(FrameMember m, string where = "mid")
    {
        double D = where switch
        {
            "a" => m.Da,
            "b" => m.Db,
            "mid" => 0.5 * (m.Da + m.Db),
            _ => throw new ArgumentException($"Unknown section station '{where}'.")
        };
        return Is800Engine.ComputeISection(D, m.Plates);
    }

    public Dictionary<string, double> SteelWeightByLine()
    {
        var w = new Dictionary<string, double>(Lines.Count);
        foreach (var ln in Lines)
        {
            double sum = 0.0;
            foreach (int mid in ln.MemberIds)
            {
                var m = MemberById[mid];
                sum += MemberProps(m).A * m.Length;
            }
            w[ln.Name] = sum * SteelConstants.RhoSteel;
        }
        return w;
    }

    public static (StationEndAction Start, StationEndAction End) EndForcesToStations(
        FrameMember m, ReadOnlySpan<double> fStart, ReadOnlySpan<double> fEnd)
    {
        double nS = fStart[0], nE = -fEnd[0];
        double vS = fStart[1], vE = -fEnd[1];
        double mS = -fStart[5], mE = fEnd[5]; // compression on local +y face
        int sg = m.SignIc;
        int jStart = m.Reversed ? m.J + 1 : m.J;
        int jEnd = m.Reversed ? m.J : m.J + 1;
        return (new StationEndAction(jStart, nS, vS, sg * mS), new StationEndAction(jEnd, nE, vE, sg * mE));
    }

    public static (double Gx, double Gy) LoadVector(FrameMember m, string dir, double w) => dir switch
    {
        "GY" => (0.0, w),
        "GX" => (w, 0.0),
        "PY" => (0.0, w * Math.Abs(m.XHatX)),
        "Y" => (w * m.YHatX, w * m.YHatY),
        _ => throw new ArgumentException($"Unsupported member load direction '{dir}'.")
    };

    public (double Fx, double Fy) CaseTotals(int lc)
    {
        var c = Cases[lc];
        double fx = 0.0, fy = 0.0;
        foreach (var it in c.Items)
        {
            if (it.IsMember)
            {
                var m = MemberById[it.TargetId];
                var (gx, gy) = LoadVector(m, it.Direction, it.WOrFx);
                fx += gx * m.Length;
                fy += gy * m.Length;
            }
            else
            {
                fx += it.WOrFx;
                fy += it.Fy;
            }
        }
        if (c.SelfWeight)
        {
            double sw = 0.0;
            foreach (var m in Members) sw += MemberProps(m).A * m.Length;
            fy -= sw * SteelConstants.GammaSteel * Input.Loads.SwFactor;
        }
        return (fx, fy);
    }

    public static Dictionary<string, int[]> LiveLoadPatterns(int nSpans)
    {
        var pats = new List<(string Key, int[] Spans)> { ("ALL", Enumerable.Range(0, nSpans).ToArray()) };
        if (nSpans > 1)
        {
            pats.Add(("ALT-A", Enumerable.Range(0, nSpans).Where(i => i % 2 == 0).ToArray()));
            pats.Add(("ALT-B", Enumerable.Range(0, nSpans).Where(i => i % 2 == 1).ToArray()));
            for (int i = 1; i < nSpans; i++)
            {
                var set = new SortedSet<int> { i - 1, i };
                for (int k = i - 3; k >= 0; k -= 2) set.Add(k);
                for (int k = i + 2; k < nSpans; k += 2) set.Add(k);
                pats.Add(($"ADJ-C{i}", set.ToArray()));
            }
        }
        var uniq = new Dictionary<string, int[]>();
        foreach (var (k, v) in pats)
        {
            if (v.Length == 0) continue;
            if (!uniq.Values.Any(existing => existing.SequenceEqual(v)))
                uniq[k] = v;
        }
        return uniq;
    }

    /// <summary>
    /// Exact port of taper_buckling.restraints(ln, fly_every) and optimiser.restraint_lengths().
    /// </summary>
    public static (int[] Inner, int[] Outer) LineRestraintStations(MemberLine ln, int flyEvery)
    {
        int n = ln.NSub;
        var outerSet = new SortedSet<int> { 0, n };
        if (ln.Type == "raf")
        {
            for (int j = 0; j <= n; j++)
                if (ln.Stations[j].IsPurlin) outerSet.Add(j);
        }
        else if (ln.Kind != "int")
        {
            for (int j = 0; j <= n; j++) outerSet.Add(j);
        }
        int[] outer = outerSet.ToArray();
        int[] seq = ln.Kind == "R-S" ? outer.Reverse().ToArray() : outer;
        var innerSet = new SortedSet<int> { 0, n };
        if (flyEvery > 0 && ln.Kind != "int")
        {
            for (int i = 0; i < seq.Length; i += flyEvery)
                innerSet.Add(seq[i]);
        }
        return (innerSet.ToArray(), outer);
    }

    public Dictionary<int, (double LIn, double LOut, double Ly, double Lz)> ComputeRestraintLengths(int flyEvery)
    {
        var outMap = new Dictionary<int, (double, double, double, double)>(Members.Count);
        foreach (var ln in Lines)
        {
            if (ln.Type == "brk")
            {
                double l2 = 2.0 * ln.Length;
                foreach (int mid in ln.MemberIds) outMap[mid] = (l2, l2, l2, l2);
                continue;
            }
            var (inner, outer) = LineRestraintStations(ln, flyEvery);
            double lz = ln.Length;
            foreach (int mid in ln.MemberIds)
            {
                int j = MemberById[mid].J;
                double Bracket(int[] sArr)
                {
                    int hi = sArr.First(s => s >= j + 1);
                    int lo = sArr.Last(s => s <= j);
                    return ln.Stations[hi].S - ln.Stations[lo].S;
                }
                double lIn = Bracket(inner);
                double lOut = Bracket(outer);
                outMap[mid] = (lIn, lOut, lIn, lz);
            }
        }
        return outMap;
    }

    /// <summary>
    /// Roof load delivered by each interior purlin per primary load case (+ = uplift, - = downward push).
    /// </summary>
    public Dictionary<(string LineName, int StationJ), Dictionary<int, double>> ComputePurlinReactions()
    {
        var outMap = new Dictionary<(string, int), Dictionary<int, double>>();
        foreach (var (lc, c) in Cases)
        {
            foreach (var it in c.Items)
            {
                if (!it.IsMember) continue;
                var m = MemberById[it.TargetId];
                var ln = Lines[m.LineIndex];
                if (ln.Type != "raf") continue;
                var (gx, gy) = LoadVector(m, it.Direction, it.WOrFx);
                double qn = gx * ln.OuterNormal.X + gy * ln.OuterNormal.Y;
                foreach (int j in new[] { m.J, m.J + 1 })
                {
                    if (j > 0 && j < ln.NSub && ln.Stations[j].IsPurlin)
                    {
                        var key = (ln.Name, j);
                        if (!outMap.TryGetValue(key, out var d))
                            outMap[key] = d = new Dictionary<int, double>();
                        d[lc] = d.GetValueOrDefault(lc) + qn * m.Length / 2.0;
                    }
                }
            }
        }
        return outMap;
    }

    private int GetOrAddNode(double x, double y)
    {
        var key = ((long)Math.Round(x * 1e6), (long)Math.Round(y * 1e6));
        if (!_nodeKey.TryGetValue(key, out int nid))
        {
            nid = Nodes.Count + 1;
            _nodeKey[key] = nid;
            Nodes[nid] = (x, y);
        }
        return nid;
    }

    private List<RoofPiece> BuildPieces()
    {
        double[] X = ColumnX();
        var ridges = new List<double>();
        if (Input.Roof == "multigable")
        {
            for (int j = 0; j < Input.Spans.Length; j++)
                ridges.Add(X[j] + Input.Spans[j] / 2.0);
        }
        else
        {
            ridges.Add(X[^1] / 2.0);
        }
        var bps = X.Concat(ridges).Select(v => Math.Round(v, 9)).Distinct().OrderBy(v => v).ToList();
        var pcs = new List<RoofPiece>(bps.Count - 1);
        for (int k = 0; k < bps.Count - 1; k++)
        {
            double a = bps[k], b = bps[k + 1];
            int span = 0;
            for (int j = 0; j < Input.Spans.Length; j++)
                if (X[j] <= a + SteelConstants.Tol) span = j;
            bool isColA = X.Any(x => Math.Abs(a - x) < 1e-6);
            bool isColB = X.Any(x => Math.Abs(b - x) < 1e-6);
            string endA = isColA ? "S" : "R";
            string endB = isColB ? "S" : "R";
            pcs.Add(new RoofPiece(
                k, a, b, YRoof(a), YRoof(b), span, $"{endA}-{endB}",
                IntA: a > 0 && a < X[^1] - SteelConstants.Tol && isColA,
                IntB: b > 0 && b < X[^1] - SteelConstants.Tol && isColB));
        }
        return pcs;
    }

    private MemberProfile DefaultRoofProfile(RoofPiece pc)
    {
        if (Input.RafterOverrides.TryGetValue(pc.Index, out var ov)) return ov;
        if (pc.Kind == "S-R")
            return (pc.IntA ? Input.RafterSrInt : Input.RafterSrExt)
                ?? throw new ArgumentException("rafter_SR template is required for S-R roof piece.");
        if (pc.Kind == "R-S")
            return ((pc.IntB ? Input.RafterSrInt : Input.RafterSrExt)
                ?? throw new ArgumentException("rafter_SR template is required for R-S roof piece.")).Mirror();
        if (pc.Kind == "S-S")
            return Input.RafterSs ?? throw new ArgumentException("single_ridge roof needs rafter_SS template.");
        throw new ArgumentException($"Unsupported piece kind '{pc.Kind}'.");
    }

    private List<(int J, double D)> SnapKnots(MemberProfile profile, List<double> fr, string name, bool reverse)
    {
        var outList = new List<(int J, double D)>(profile.Knots.Count);
        foreach (var knot in profile.Knots)
        {
            int bestJ = 0;
            double bestDist = double.PositiveInfinity;
            for (int i = 0; i < fr.Count; i++)
            {
                double dist = Math.Round(Math.Abs(fr[i] - knot.SFrac), 12);
                bool better = dist < bestDist || (dist == bestDist && (reverse ? i > bestJ : i < bestJ));
                if (better) { bestDist = dist; bestJ = i; }
            }
            outList.Add((bestJ, knot.DepthM));
            if (Math.Abs(fr[bestJ] - knot.SFrac) > 1e-6)
                Warnings.Add($"{name}: knot s={knot.SFrac:F3} snapped to station {bestJ} (s={fr[bestJ]:F3})");
        }
        for (int i = 0; i < outList.Count - 1; i++)
        {
            if (outList[i + 1].J <= outList[i].J)
                throw new ArgumentException($"{name}: two knots snapped to the same station.");
        }
        return outList;
    }

    private MemberLine AddLine(
        string name, string ltype, string kind,
        (double X, double Y) p0, (double X, double Y) p1,
        int nSub, MemberProfile profile, (double X, double Y) outerNormal,
        int? span = null, int purlinEvery = 1, string? baseSupport = null, IReadOnlyList<double>? extra = null)
    {
        profile.Validate(name);
        var fr = Enumerable.Range(0, nSub + 1).Select(j => (double)j / nSub).ToList();
        if (extra is { Count: > 0 })
        {
            var placed = new HashSet<double>();
            foreach (double s in extra)
            {
                int j = 0;
                double best = double.PositiveInfinity;
                for (int i = 0; i < fr.Count; i++)
                {
                    double d = Math.Abs(fr[i] - s);
                    if (d < best) { best = d; j = i; }
                }
                if (Math.Abs(fr[j] - s) < 1e-9) { placed.Add(fr[j]); continue; }
                if (j > 0 && j < fr.Count - 1 && Math.Abs(fr[j] - s) < 0.25 / nSub && !placed.Contains(fr[j]))
                    fr[j] = s;
                else
                {
                    fr.Add(s);
                    fr.Sort();
                }
                placed.Add(s);
            }
        }
        int n = fr.Count - 1;
        if (n > 99) throw new ArgumentException($"{name}: {n} sub-members > 99 (ID scheme); increase spacing.");
        var knots = SnapKnots(profile, fr, name, reverse: kind == "R-S");
        double L = Math.Sqrt((p1.X - p0.X) * (p1.X - p0.X) + (p1.Y - p0.Y) * (p1.Y - p0.Y));

        var stations = new List<LineStation>(n + 1);
        for (int j = 0; j <= n; j++)
        {
            double t = fr[j];
            double x = p0.X + t * (p1.X - p0.X);
            double y = p0.Y + t * (p1.Y - p0.Y);
            double D = knots[0].D;
            for (int k = 0; k < knots.Count - 1; k++)
            {
                if (j >= knots[k].J && j <= knots[k + 1].J)
                {
                    D = knots[k].D + (knots[k + 1].D - knots[k].D) * (fr[j] - fr[knots[k].J]) / (fr[knots[k + 1].J] - fr[knots[k].J]);
                    break;
                }
            }
            stations.Add(new LineStation(j, GetOrAddNode(x, y), x, y, t * L, t, D, j % purlinEvery == 0));
        }

        var line = new MemberLine
        {
            Index = Lines.Count,
            Name = name,
            Type = ltype,
            Kind = kind,
            Span = span,
            Length = L,
            NSub = n,
            OuterNormal = outerNormal,
            Stations = stations,
            Knots = knots.Select(k => new SnappedKnot(k.J, fr[k.J] * L, fr[k.J], k.D)).ToList(),
            Plates = profile.SegmentPlates.ToList(),
        };

        int prefixBase = ltype switch { "col" => 10000, "raf" => 20000, "brk" => 30000, _ => 40000 };
        int baseId = prefixBase + 100 * int.Parse(name[1..]);

        for (int j = 0; j < n; j++)
        {
            var a = stations[j];
            var b = stations[j + 1];
            int seg = 0;
            for (int k = 0; k < knots.Count - 1; k++)
                if (knots[k].J <= j) seg = k;
            bool reversed = b.DepthM > a.DepthM + 1e-9;
            var st = reversed ? b : a;
            var en = reversed ? a : b;
            double ex = en.X - st.X, ey = en.Y - st.Y;
            double lm = Math.Sqrt(ex * ex + ey * ey);
            double xhx = ex / lm, xhy = ey / lm;
            double yhx, yhy, zz;
            if (Math.Abs(xhx) < 1e-9) { yhx = -xhy; yhy = 0.0; zz = 1.0; }
            else if (xhx > 0) { yhx = -xhy; yhy = xhx; zz = 1.0; }
            else { yhx = xhy; yhy = -xhx; zz = -1.0; }
            bool topIsOuter = (yhx * outerNormal.X + yhy * outerNormal.Y) > 0;
            int mid = baseId + j + 1;

            var m = new FrameMember(
                mid, line.Index, name, j, seg,
                a.NodeId, b.NodeId, st.NodeId, en.NodeId, reversed,
                lm, a.DepthM, b.DepthM, st.DepthM, en.DepthM,
                profile.SegmentPlates[seg], topIsOuter, topIsOuter ? -1 : +1,
                xhx, xhy, yhx, yhy, zz, a.IsPurlin, b.IsPurlin);
            Members.Add(m);
            MemberById[mid] = m;
            line.MemberIds.Add(mid);
        }

        Lines.Add(line);
        if (!string.IsNullOrEmpty(baseSupport))
            Supports[stations[0].NodeId] = baseSupport;
        return line;
    }

    private void Build()
    {
        if (Input.Roof is not ("multigable" or "single_ridge"))
            throw new ArgumentException("roof must be 'multigable' or 'single_ridge'.");
        if (Input.DesignCode is not ("2007" or "2026"))
            throw new ArgumentException("Unknown IS 800 edition (must be '2007' or '2026').");

        double[] X = ColumnX();
        int nc = Input.Spans.Length + 1;
        foreach (var cr in Input.Cranes)
        {
            if (cr.SpanIndex < 0 || cr.SpanIndex >= Input.Spans.Length)
                throw new ArgumentException($"Crane span index {cr.SpanIndex} out of range.");
            double hMin = Math.Min(YRoof(X[cr.SpanIndex]), YRoof(X[cr.SpanIndex + 1]));
            if (!(cr.BracketLevel > 0 && cr.BracketLevel < hMin))
                throw new ArgumentException($"Crane bracket level {cr.BracketLevel} m must be between 0 and {hMin:F2} m.");
            if (!(cr.E > 0 && 2.0 * cr.E < Input.Spans[cr.SpanIndex]))
                throw new ArgumentException($"Crane bracket length e={cr.E} m does not fit span.");
        }
        if (Input.Cranes.Count > 0 && Input.Bracket is null)
            throw new ArgumentException("Cranes require a bracket profile.");

        // Columns (base -> top)
        for (int c = 0; c < nc; c++)
        {
            double x = X[c];
            double h = YRoof(x);
            bool ext = c == 0 || c == nc - 1;
            int nSub = ext ? Math.Max(2, (int)Math.Ceiling(h / Input.GirtSpacing - 1e-9)) : Input.InteriorColSubdiv;
            var prof = (ext ? Input.ColExt : Input.ColInt) ?? throw new ArgumentException($"Missing column profile for C{c}.");
            string kind = ext ? (c == 0 ? "ext_L" : "ext_R") : "int";
            var normal = ext ? (c == 0 ? (-1.0, 0.0) : (1.0, 0.0)) : (-1.0, 0.0);
            string sup = ext ? Input.BaseExt : Input.BaseInt;
            var levels = Input.Cranes.Where(cr => c == cr.SpanIndex || c == cr.SpanIndex + 1)
                                     .Select(cr => cr.BracketLevel / h).Distinct().OrderBy(v => v).ToList();
            AddLine($"C{c}", "col", kind, (x, 0.0), (x, h), nSub, prof, normal, baseSupport: sup, extra: levels);
        }

        // Roof pieces (left -> right)
        Pieces = BuildPieces();
        int k = Math.Max(1, Input.StationsPerPurlin);
        foreach (var pc in Pieces)
        {
            double dx = pc.X1 - pc.X0, dy = pc.Y1 - pc.Y0;
            double L = Math.Sqrt(dx * dx + dy * dy);
            int nP = Math.Max(1, (int)Math.Ceiling(L / Input.PurlinSpacing - 1e-9));
            AddLine($"R{pc.Index}", "raf", pc.Kind, (pc.X0, pc.Y0), (pc.X1, pc.Y1),
                nP * k, DefaultRoofProfile(pc), (-dy / L, dx / L), span: pc.Span, purlinEvery: k);
        }

        // Crane brackets
        for (int ci = 0; ci < Input.Cranes.Count; ci++)
        {
            var cr = Input.Cranes[ci];
            for (int side = 0; side <= 1; side++)
            {
                int col = side == 0 ? cr.SpanIndex : cr.SpanIndex + 1;
                double x = X[col];
                double tip = side == 0 ? x + cr.E : x - cr.E;
                Brackets.Add(AddLine($"B{2 * ci + side}", "brk", "brk",
                    (x, cr.BracketLevel), (tip, cr.BracketLevel), 1, Input.Bracket!, (0.0, 1.0)));
            }
        }

        // Leaning interior column top MZ release
        if (Input.InteriorColumns == "leaning")
        {
            foreach (var ln in Lines)
            {
                if (ln.Type == "col" && ln.Kind == "int")
                {
                    int topNode = ln.Stations[^1].NodeId;
                    var m = MemberById[ln.MemberIds[^1]];
                    Releases.Add((m.Id, m.StartNode == topNode ? "START" : "END"));
                }
            }
        }

        BuildLoads();
    }

    private void BuildLoads()
    {
        var ld = Input.Loads;
        double[] X = ColumnX();
        int n = Input.Spans.Length;
        var raf = Members.Where(m => m.LineName.StartsWith("R", StringComparison.Ordinal)).ToList();
        var extCols = Members.Where(m => Lines[m.LineIndex].Kind is "ext_L" or "ext_R").ToList();

        void AddCase(int lc, string title, string? ltype, List<LoadItem> items, bool sw = false, string grp = "primary")
            => Cases[lc] = new LoadCaseDef(lc, title, ltype, items, sw, grp);

        var dlItems = new List<LoadItem>();
        if (ld.QSdlSlope != 0)
            foreach (var m in raf) dlItems.Add(new LoadItem(true, m.Id, "GY", -ld.QSdlSlope * Input.Bay));
        if (ld.QWall != 0)
            foreach (var m in extCols) dlItems.Add(new LoadItem(true, m.Id, "GY", -ld.QWall * Input.Bay));

        for (int ci = 0; ci < Input.Cranes.Count; ci++)
        {
            var cr = Input.Cranes[ci];
            var R = cr.ComputeReactions(Input.Spans[cr.SpanIndex], Input.Bay);
            var bl = Brackets[2 * ci];
            var br = Brackets[2 * ci + 1];
            var info = new CraneRuntimeInfo(
                ci, cr.SpanIndex, R, cr.BracketLevel + cr.GantryDepth,
                (bl.Stations[^1].NodeId, br.Stations[^1].NodeId),
                (bl.Stations[0].NodeId, br.Stations[0].NodeId), cr.GantryDepth);
            CraneInfo.Add(info);
            if (R.G != 0)
            {
                dlItems.Add(new LoadItem(false, info.Tips.Left, "", 0.0, -R.G));
                dlItems.Add(new LoadItem(false, info.Tips.Right, "", 0.0, -R.G));
            }
        }
        AddCase(1, "DL SELFWT+SDL+WALL" + (Input.Cranes.Count > 0 ? "+GANTRY" : ""), "DEAD", dlItems, sw: true);

        var collItems = ld.QCollPlan != 0
            ? raf.Select(m => new LoadItem(true, m.Id, "PY", -ld.QCollPlan * Input.Bay)).ToList()
            : new List<LoadItem>();
        AddCase(2, "COLLATERAL", "DEAD", collItems);

        for (int j = 0; j < n; j++)
        {
            int lc = 101 + j;
            var ms = raf.Where(m => Lines[m.LineIndex].Span == j)
                        .Select(m => new LoadItem(true, m.Id, "PY", -ld.QLlPlan * Input.Bay)).ToList();
            AddCase(lc, $"ROOF LL SPAN {j + 1}", "LIVE", ms);
            LcLl.Add(lc);
        }

        var roofLines = Lines.Where(l => l.Type == "raf").ToList();
        for (int w = 0; w < ld.WindCases.Count; w++)
        {
            var wc = ld.WindCases[w];
            if (wc.CpeRoof.Count != roofLines.Count)
                throw new ArgumentException($"Wind case '{wc.Title}': {wc.CpeRoof.Count} roof Cpe values for {roofLines.Count} pieces.");
            var wItems = new List<LoadItem>();
            foreach (var m in extCols)
            {
                bool left = Lines[m.LineIndex].Kind == "ext_L";
                double cpe = left ? wc.CpeWallLeft : wc.CpeWallRight;
                double p = (cpe - wc.Cpi) * ld.PdWind * Input.Bay;
                wItems.Add(new LoadItem(true, m.Id, "GX", left ? p : -p));
            }
            for (int pi = 0; pi < roofLines.Count; pi++)
            {
                double p = (wc.CpeRoof[pi] - wc.Cpi) * ld.PdWind * Input.Bay;
                foreach (int mid in roofLines[pi].MemberIds)
                    wItems.Add(new LoadItem(true, mid, "Y", -p));
            }
            int lc = 201 + w;
            string title = $"WL {wc.Title}";
            AddCase(lc, title.Length > 40 ? title[..40] : title, "WIND", wItems);
            LcWl.Add(lc);
        }

        foreach (var ci in CraneInfo)
        {
            int b = 501 + 10 * ci.CraneIndex;
            int k = ci.CraneIndex + 1;
            var R = ci.Reactions;
            AddCase(b, $"CRANE {k} VERT MAX LEFT RAIL", "LIVE", new List<LoadItem>
            {
                new(false, ci.Tips.Left, "", 0.0, -R.RMax), new(false, ci.Tips.Right, "", 0.0, -R.RMin)
            });
            AddCase(b + 1, $"CRANE {k} VERT MAX RIGHT RAIL", "LIVE", new List<LoadItem>
            {
                new(false, ci.Tips.Left, "", 0.0, -R.RMin), new(false, ci.Tips.Right, "", 0.0, -R.RMax)
            });
            AddCase(b + 2, $"CRANE {k} SURGE LEFT RAIL +X", "LIVE", new List<LoadItem>
            {
                new(false, ci.Roots.Left, "", R.H, 0.0, -R.H * ci.GantryDepth)
            });
            AddCase(b + 3, $"CRANE {k} SURGE RIGHT RAIL +X", "LIVE", new List<LoadItem>
            {
                new(false, ci.Roots.Right, "", R.H, 0.0, -R.H * ci.GantryDepth)
            });
            LcCl.AddRange(new[] { b, b + 1, b + 2, b + 3 });
        }

        // Notional horizontal loads (IS 800 Cl. 4.3.6: 0.5% gravity at column tops)
        double[] trib = new double[n + 1];
        for (int j = 0; j < n; j++) { trib[j] += Input.Spans[j] / 2.0; trib[j + 1] += Input.Spans[j] / 2.0; }
        double wTot = X[^1];
        double rafSw = raf.Sum(m => MemberProps(m).A * m.Length) * SteelConstants.GammaSteel * ld.SwFactor;
        double rafSlopeLen = raf.Sum(m => m.Length);
        double gDl = rafSw + ld.QSdlSlope * Input.Bay * rafSlopeLen;
        double gColl = ld.QCollPlan * Input.Bay * wTot;
        var n301 = Enumerable.Range(0, n + 1)
            .Select(c => new LoadItem(false, ColTopNode(c), "", SteelConstants.NotionalFraction * (gDl + gColl) * trib[c] / wTot, 0.0))
            .ToList();
        AddCase(301, "NOTIONAL DL+COLL +X", null, n301);

        for (int j = 0; j < n; j++)
        {
            double g = ld.QLlPlan * Input.Bay * Input.Spans[j];
            int lc = 311 + j;
            AddCase(lc, $"NOTIONAL LL SPAN {j + 1} +X", null, new List<LoadItem>
            {
                new(false, ColTopNode(j), "", SteelConstants.NotionalFraction * g / 2.0, 0.0),
                new(false, ColTopNode(j + 1), "", SteelConstants.NotionalFraction * g / 2.0, 0.0),
            });
            LcNl.Add(lc);
        }

        // Virtual unit cases (SLS)
        for (int c = 0; c <= n; c++)
        {
            int top = ColTopNode(c);
            AddCase(401 + c, $"VIRTUAL UNIT FX TOP C{c}", null, new List<LoadItem> { new(false, top, "", 1.0, 0.0) }, grp: "virtual");
            VirtualCases[401 + c] = new VirtualCaseInfo("drift", c, -1, top, Array.Empty<int>());
        }
        var rNodes = new Dictionary<int, double>();
        foreach (var ln in roofLines)
            foreach (var st in ln.Stations) rNodes[st.NodeId] = st.X;
        for (int j = 0; j < n; j++)
        {
            double xm = X[j] + Input.Spans[j] / 2.0;
            int mid = rNodes.OrderBy(kv => Math.Abs(kv.Value - xm)).First().Key;
            int a = ColTopNode(j), b = ColTopNode(j + 1);
            AddCase(451 + j, $"VIRTUAL REL DEFL SPAN {j + 1}", null, new List<LoadItem>
            {
                new(false, mid, "", 0.0, -1.0), new(false, a, "", 0.0, 0.5), new(false, b, "", 0.0, 0.5)
            }, grp: "virtual");
            VirtualCases[451 + j] = new VirtualCaseInfo("rel_defl", -1, j, mid, new[] { a, b });
        }

        BuildCombos();
    }

    private List<(string Name, List<(int Lc, double F)> Pairs)> CraneVariants()
    {
        var outList = new List<(string, List<(int, double)>)>();
        for (int idx = 0; idx < CraneInfo.Count; idx++)
        {
            var ci = CraneInfo[idx];
            int b = 501 + 10 * ci.CraneIndex;
            int k = ci.CraneIndex + 1;
            for (int v = 0; v <= 1; v++)
                for (int h = 0; h <= 1; h++)
                    foreach (int sg in new[] { 1, -1 })
                        outList.Add(($"K{k}V{(v == 0 ? 'L' : 'R')}H{(h == 0 ? 'L' : 'R')}{(sg > 0 ? '+' : '-')}",
                            new List<(int, double)> { (b + v, 1.0), (b + 2 + h, sg) }));
        }
        for (int i = 0; i < CraneInfo.Count; i++)
        {
            for (int j = i + 1; j < CraneInfo.Count; j++)
            {
                var a = CraneInfo[i];
                var c = CraneInfo[j];
                int ba = 501 + 10 * a.CraneIndex, bc = 501 + 10 * c.CraneIndex;
                for (int va = 0; va <= 1; va++)
                    for (int vc = 0; vc <= 1; vc++)
                        foreach (int sg in new[] { 1, -1 })
                            outList.Add(($"K{a.CraneIndex + 1}{(va == 0 ? 'L' : 'R')}K{c.CraneIndex + 1}{(vc == 0 ? 'L' : 'R')}{(sg > 0 ? '+' : '-')}",
                                new List<(int, double)> { (ba + va, 1.0), (ba + 2 + va, sg), (bc + vc, 1.0), (bc + 2 + vc, sg) }));
            }
        }
        return outList;
    }

    private List<LoadCombo> ExpandRules(IReadOnlyList<LoadRule> rules, int startLc, string prefix)
    {
        var pats = LiveLoadPatterns(Input.Spans.Length);
        var outList = new List<LoadCombo>();
        int lc = startLc;
        var craneVars = CraneVariants();

        foreach (var r in rules)
        {
            if ((r.W != 0 && LcWl.Count == 0) || (r.Cl != 0 && CraneInfo.Count == 0))
                continue;
            var plist = r.LlMode == "patterns"
                ? pats.Select(kv => ((string?)kv.Key, (int[]?)kv.Value)).ToList()
                : r.LlMode == "ALL"
                    ? new List<(string?, int[]?)> { ("ALL", pats["ALL"]) }
                    : new List<(string?, int[]?)> { (null, null) };
            var wl = r.W != 0 ? LcWl.Select(x => (int?)x).ToList() : new List<int?> { null };
            int[] nSigns = r.Notional ? new[] { 1, -1 } : new[] { 0 };
            var cvs = r.Cl != 0
                ? craneVars.Select(v => ((string?)v.Name, (List<(int, double)>?)v.Pairs)).ToList()
                : new List<(string?, List<(int, double)>?)> { (null, null) };

            foreach (var (pname, pat) in plist)
            foreach (var w in wl)
            foreach (int ns in nSigns)
            foreach (var (cname, cv) in cvs)
            {
                var pairs = new List<(int, double)>();
                if (r.D != 0) pairs.Add((1, r.D));
                if (r.C != 0) pairs.Add((2, r.C));
                if (r.L != 0 && pat is not null)
                    foreach (int sp in pat) pairs.Add((LcLl[sp], r.L));
                if (r.W != 0 && w.HasValue) pairs.Add((w.Value, r.W));
                if (r.Cl != 0 && cv is not null)
                    foreach (var (clc, f) in cv) pairs.Add((clc, r.Cl * f));
                if (ns != 0)
                {
                    if (r.D != 0 || r.C != 0) pairs.Add((301, ns * Math.Max(r.D, r.C)));
                    if (r.L != 0 && pat is not null)
                        foreach (int sp in pat) pairs.Add((LcNl[sp], ns * r.L));
                }

                string tag = r.Tag;
                if (pname is not null) tag += $" L[{pname}]";
                if (w.HasValue) tag += $" W{w.Value - 200}";
                if (ns != 0) tag += ns > 0 ? " N+X" : " N-X";
                if (cname is not null) tag += $" {cname}";
                string title = $"{prefix}{lc - startLc + 1:D2} {tag}";
                if (title.Length > 48) title = title[..48];
                outList.Add(new LoadCombo(lc, title, pairs, GravityOnly: r.W == 0));
                lc++;
            }
        }
        return outList;
    }

    private void BuildCombos()
    {
        var ulsRules = UlsRules2007.ToList();
        var slsRules = SlsRules2007.ToList();
        if (Input.DesignCode == "2026")
        {
            ulsRules = ulsRules.Select(r => r.L != 0 ? r with { LlMode = "patterns" } : r).ToList();
            slsRules = slsRules.Select(r => r.L != 0 ? r with { LlMode = "patterns" } : r).ToList();
            slsRules.Add(new LoadRule("D+W", 1.0, 1.0, 0.0, 1.0));
            slsRules.Add(new LoadRule("D+L+CL", 1.0, 1.0, 1.0, 0.0, 1.0, false, "patterns"));
            slsRules.Add(new LoadRule("D+0.8(L+CL+W)", 1.0, 1.0, 0.8, 0.8, 0.8, false, "patterns"));
        }
        Uls = ExpandRules(ulsRules, 1001, "U");
        Sls = ExpandRules(slsRules, 2001 + 1000 * (Uls.Count / 1000), "S");
    }
}

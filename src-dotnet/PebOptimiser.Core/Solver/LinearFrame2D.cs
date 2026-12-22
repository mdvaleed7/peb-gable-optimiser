using PebOptimiser.Core.Model;

namespace PebOptimiser.Core.Solver;

public sealed record LinearSolveResult(
    Dictionary<int, (double Ux, double Uy, double Rz)> Displacements,
    Dictionary<int, (double Fx, double Fy, double Mz)> Reactions,
    Dictionary<int, (double[] Start6, double[] End6)> MemberEndForces);

public sealed record PDeltaAnalysisResult(
    bool Success,
    string? Error,
    Dictionary<int, double[][]> UlsEndForces,             // lc -> [memberIdx][6]: [fx1,fy1,mz1,fx2,fy2,mz2]
    Dictionary<int, Dictionary<int, (double Ux, double Uy)>> SlsDisplacements,
    Dictionary<int, double> BucklingLambdaCr);

/// <summary>
/// High-performance 2D plane-frame finite element solver (first-order linear, iterative P-Delta,
/// and elastic buckling lambda_cr) using Reverse Cuthill-McKee bandwidth reduction and zero-allocation
/// BandedSpdSolver Cholesky factorization. Matches peb_frame_model.LinearFrame2D and optimiser.evaluate().
/// </summary>
public sealed class LinearFrame2D
{
    public const int PDeltaMaxIter = 25;

    internal sealed class ElementData
    {
        public required FrameMember Member { get; init; }
        public required double[,] KLocal { get; init; }   // 6x6 condensed
        public required double[,] K0 { get; init; }       // 6x6 uncondensed
        public required double[,] GLocal { get; init; }   // 6x6 geometric per unit compression
        public required double[,] T { get; init; }        // 6x6 local <- global
        public required int[] GlobalDofs { get; init; }   // length 6
        public TaperedElasticMember? Tapered { get; init; }
        public required int[] ReleasedLocalDofs { get; init; }
        public required int[] FreePos { get; init; }      // -1 if restrained, else index in FreeDofs
        public required double[,] GGlobalFree { get; init; } // 6x6 global Kg = T^T * GLocal * T
    }

    public FrameModel Model { get; }
    public int[] NodeIds { get; }
    public Dictionary<int, int> NodeDofOffset { get; }
    public int TotalDofs { get; }
    public int[] FreeDofs { get; }
    internal ElementData[] Elements { get; }

    private readonly BandedSpdSolver _banded;
    private readonly int[] _perm;      // new -> old (index into FreeDofs)
    private readonly int[] _pos;       // old -> new (index into BandedSpdSolver)
    private readonly double[] _kBand;  // upper banded K_ff in RCM order
    private readonly double[] _kFactor;// Cholesky factor of _kBand
    public bool IsSingular { get; }

    // Precomputed scatter table for fast K - Kg(N) band updates
    private readonly (int ElIdx, int BandOffset, double Coeff)[] _gScatter;

    public LinearFrame2D(FrameModel model, bool shear = false)
    {
        Model = model;
        NodeIds = model.Nodes.Keys.OrderBy(id => id).ToArray();
        NodeDofOffset = new Dictionary<int, int>(NodeIds.Length);
        for (int i = 0; i < NodeIds.Length; i++) NodeDofOffset[NodeIds[i]] = 3 * i;
        TotalDofs = 3 * NodeIds.Length;

        var fixedSet = new HashSet<int>();
        foreach (var (nd, sup) in model.Supports)
        {
            int d = NodeDofOffset[nd];
            fixedSet.Add(d);
            fixedSet.Add(d + 1);
            if (sup.Equals("FIXED", StringComparison.OrdinalIgnoreCase))
                fixedSet.Add(d + 2);
        }
        FreeDofs = Enumerable.Range(0, TotalDofs).Where(d => !fixedSet.Contains(d)).ToArray();
        int nf = FreeDofs.Length;
        var freeIndex = new Dictionary<int, int>(nf);
        for (int i = 0; i < nf; i++) freeIndex[FreeDofs[i]] = i;

        var relMap = model.Releases.ToDictionary(r => r.MemberId, r => r.End);
        Elements = new ElementData[model.Members.Count];
        var adj = new HashSet<int>[nf];
        for (int i = 0; i < nf; i++) adj[i] = new HashSet<int>();

        for (int ei = 0; ei < model.Members.Count; ei++)
        {
            var m = model.Members[ei];
            var pr = model.MemberProps(m);
            double? asShear = null;
            if (shear && Math.Abs(m.Da - m.Db) < 1e-9)
                asShear = (0.5 * (m.Da + m.Db) - m.Plates.TfIn - m.Plates.TfOut) * m.Plates.Tw;

            var tapered = Math.Abs(m.F1 - m.F3) >= 1e-9
                ? new TaperedElasticMember(m.Length, m.F1, m.F3, m.Plates) : null;
            double[,] k0 = tapered?.Stiffness ?? BuildLocalStiffness(SteelConstants.ESteel, pr.A, pr.Iz, m.Length, asShear);
            int[] rel = relMap.TryGetValue(m.Id, out string? end)
                ? new[] { end == "START" ? 2 : 5 }
                : Array.Empty<int>();
            var (kCond, _) = Condense(k0, new double[6], rel);
            double[,] gLoc = BuildLocalGeometric(m.Length, rel.Length > 0);
            double[,] T = BuildTransform(m);
            double[,] gGlob = MatMulAtBA(T, gLoc);

            int dStart = NodeDofOffset[m.StartNode];
            int dEnd = NodeDofOffset[m.EndNode];
            int[] idx = { dStart, dStart + 1, dStart + 2, dEnd, dEnd + 1, dEnd + 2 };
            int[] fPos = new int[6];
            for (int a = 0; a < 6; a++)
                fPos[a] = freeIndex.TryGetValue(idx[a], out int fi) ? fi : -1;

            for (int a = 0; a < 6; a++)
            {
                if (fPos[a] < 0) continue;
                for (int b = 0; b < 6; b++)
                    if (fPos[b] >= 0 && fPos[a] != fPos[b]) adj[fPos[a]].Add(fPos[b]);
            }

            Elements[ei] = new ElementData
            {
                Member = m, KLocal = kCond, K0 = k0, GLocal = gLoc, T = T, Tapered = tapered,
                GlobalDofs = idx, ReleasedLocalDofs = rel, FreePos = fPos, GGlobalFree = gGlob
            };
        }

        // Reverse Cuthill-McKee ordering for minimal band width
        (_perm, _pos) = ComputeRcmPermutation(nf, adj);
        int maxBw = 0;
        for (int u = 0; u < nf; u++)
            foreach (int v in adj[u])
                maxBw = Math.Max(maxBw, Math.Abs(_pos[u] - _pos[v]));

        _banded = new BandedSpdSolver(nf, maxBw);
        _kBand = _banded.AllocateBand();
        var gScatterList = new List<(int, int, double)>(Elements.Length * 21);

        for (int ei = 0; ei < Elements.Length; ei++)
        {
            var e = Elements[ei];
            double[,] kGlob = MatMulAtBA(e.T, e.KLocal);
            for (int a = 0; a < 6; a++)
            {
                int fa = e.FreePos[a];
                if (fa < 0) continue;
                int pa = _pos[fa];
                for (int b = 0; b < 6; b++)
                {
                    int fb = e.FreePos[b];
                    if (fb < 0) continue;
                    int pb = _pos[fb];
                    if (pa <= pb)
                    {
                        _banded.AddUpper(_kBand, pa, pb, kGlob[a, b]);
                        double gv = e.GGlobalFree[a, b];
                        if (Math.Abs(gv) > 0.0)
                            gScatterList.Add((ei, (maxBw + pa - pb) * nf + pb, gv));
                    }
                }
            }
        }
        _gScatter = gScatterList.ToArray();

        _kFactor = (double[])_kBand.Clone();
        IsSingular = !_banded.FactorInPlace(_kFactor);
    }

    public (double[] GlobalLoad, double[][] LocalFef) AssembleLoads(IReadOnlyList<(int Lc, double Factor)> combo)
    {
        double[] F = new double[TotalDofs];
        double[][] fef = new double[Elements.Length][];
        var elMap = new Dictionary<int, int>(Elements.Length);
        for (int i = 0; i < Elements.Length; i++)
        {
            fef[i] = new double[6];
            elMap[Elements[i].Member.Id] = i;
        }

        foreach (var (lc, fac) in combo)
        {
            if (fac == 0.0) continue;
            var c = Model.Cases[lc];
            foreach (var it in c.Items)
            {
                if (!it.IsMember)
                {
                    int d = NodeDofOffset[it.TargetId];
                    F[d] += fac * it.WOrFx;
                    F[d + 1] += fac * it.Fy;
                    F[d + 2] += fac * it.Mz;
                }
                else
                {
                    AddMemberUdl(elMap[it.TargetId], it.Direction, fac * it.WOrFx, F, fef);
                }
            }
            if (c.SelfWeight)
            {
                double gamma = SteelConstants.GammaSteel * Model.Input.Loads.SwFactor;
                for (int i = 0; i < Elements.Length; i++)
                {
                    var e = Elements[i];
                    var m = e.Member;
                    if (e.Tapered is null)
                        AddMemberUdl(i, "GY", -fac * Model.MemberProps(m).A * gamma, F, fef);
                    else
                        AddMemberUdl(i, "GY", -fac * Is800Engine.ComputeISection(m.F1, m.Plates).A * gamma,
                            F, fef, -fac * Is800Engine.ComputeISection(m.F3, m.Plates).A * gamma);
                }
            }
        }
        return (F, fef);
    }

    public LinearSolveResult SolveLinear(IReadOnlyList<(int Lc, double Factor)> combo)
    {
        if (IsSingular) throw new InvalidOperationException("Frame stiffness matrix is singular.");
        var (F, fef) = AssembleLoads(combo);
        double[] u = new double[TotalDofs];
        SolveWithFactor(_kFactor, F, u);

        // Compute reactions R = K u - F (assemble K*u element-wise to stay O(nm))
        double[] Ku = new double[TotalDofs];
        var ends = new Dictionary<int, (double[] Start6, double[] End6)>(Elements.Length);
        double[] uGlob = new double[6], uLoc = new double[6], fLoc = new double[6];

        for (int i = 0; i < Elements.Length; i++)
        {
            var e = Elements[i];
            for (int a = 0; a < 6; a++) uGlob[a] = u[e.GlobalDofs[a]];
            MatVec6(e.T, uGlob, uLoc);
            MatVec6(e.KLocal, uLoc, fLoc);

            // Global K*u contribution = T^T * (KLocal * uLoc)
            for (int a = 0; a < 6; a++)
            {
                double s = 0.0;
                for (int k = 0; k < 6; k++) s += e.T[k, a] * fLoc[k];
                Ku[e.GlobalDofs[a]] += s;
            }

            for (int a = 0; a < 6; a++) fLoc[a] += fef[i][a];
            ends[e.Member.Id] = (
                new[] { fLoc[0], fLoc[1], 0.0, 0.0, 0.0, fLoc[2] },
                new[] { fLoc[3], fLoc[4], 0.0, 0.0, 0.0, fLoc[5] }
            );
        }

        var disp = new Dictionary<int, (double, double, double)>(NodeIds.Length);
        foreach (int nd in NodeIds)
        {
            int d = NodeDofOffset[nd];
            disp[nd] = (u[d], u[d + 1], u[d + 2]);
        }
        var react = new Dictionary<int, (double, double, double)>(Model.Supports.Count);
        foreach (int nd in Model.Supports.Keys)
        {
            int d = NodeDofOffset[nd];
            react[nd] = (Ku[d] - F[d], Ku[d + 1] - F[d + 1], Ku[d + 2] - F[d + 2]);
        }
        return new LinearSolveResult(disp, react, ends);
    }

    /// <summary>
    /// Full iterative P-Delta analysis of ULS combinations + linear SLS displacements + optional elastic
    /// buckling factor lambda_cr for gravity ULS combinations. Matches optimiser.evaluate().
    /// </summary>
    public PDeltaAnalysisResult RunPDeltaAndSls(IReadOnlySet<int>? onlyUls = null, bool computeBuckling = true)
    {
        if (IsSingular)
            return new PDeltaAnalysisResult(false, "Singular stiffness (mechanism) - check releases / connectivity.", new(), new(), new());

        var ulsCombos = onlyUls is null ? Model.Uls : Model.Uls.Where(c => onlyUls.Contains(c.Lc)).ToList();
        var ulsPrim = new HashSet<int>();
        foreach (var c in ulsCombos) foreach (var (lc, _) in c.Pairs) ulsPrim.Add(lc);
        var slsPrim = new HashSet<int>();
        foreach (var c in Model.Sls) foreach (var (lc, _) in c.Pairs) slsPrim.Add(lc);

        int nf = FreeDofs.Length;
        int nm = Elements.Length;
        var ffFree = new Dictionary<int, double[]>();
        var fefPrim = new Dictionary<int, double[][]>();
        var uSlsPrim = new Dictionary<int, double[]>();

        foreach (int lc in ulsPrim.Union(slsPrim).OrderBy(x => x))
        {
            var (load, fef) = AssembleLoads(new[] { (lc, 1.0) });
            if (ulsPrim.Contains(lc))
            {
                var lf = new double[nf];
                for (int i = 0; i < nf; i++) lf[i] = load[FreeDofs[i]];
                ffFree[lc] = lf;
                fefPrim[lc] = fef;
            }
            if (slsPrim.Contains(lc))
            {
                var u = new double[TotalDofs];
                SolveWithFactor(_kFactor, load, u);
                uSlsPrim[lc] = u;
            }
        }

        // Iterative P-Delta per ULS combo
        var ulsEnds = new Dictionary<int, double[][]>(ulsCombos.Count);
        var bandWork = new double[_kBand.Length];
        var rhsPerm = new double[nf];
        var uFull = new double[TotalDofs];
        var uGlob = new double[6];
        var uLoc = new double[6];
        var fCombo = new double[nf];
        var fefCombo = new double[nm][];
        for (int i = 0; i < nm; i++) fefCombo[i] = new double[6];
        var axialN = new double[nm];
        var nextN = new double[nm];

        foreach (var c in ulsCombos)
        {
            Array.Clear(fCombo);
            for (int i = 0; i < nm; i++) Array.Clear(fefCombo[i]);
            foreach (var (lc, fac) in c.Pairs)
            {
                var lp = ffFree[lc];
                for (int i = 0; i < nf; i++) fCombo[i] += fac * lp[i];
                var fp = fefPrim[lc];
                for (int i = 0; i < nm; i++)
                    for (int k = 0; k < 6; k++) fefCombo[i][k] += fac * fp[i][k];
            }

            Array.Clear(axialN);
            var memberForces = new double[nm][];
            for (int i = 0; i < nm; i++) memberForces[i] = new double[6];
            bool converged = false;

            for (int iter = 0; iter < PDeltaMaxIter; iter++)
            {
                double[] activeFactor;
                if (iter == 0)
                {
                    activeFactor = _kFactor;
                }
                else
                {
                    Array.Copy(_kBand, bandWork, _kBand.Length);
                    for (int s = 0; s < _gScatter.Length; s++)
                    {
                        var (ei, off, coeff) = _gScatter[s];
                        bandWork[off] -= axialN[ei] * coeff;
                    }
                    if (!_banded.FactorInPlace(bandWork))
                        return new PDeltaAnalysisResult(false, $"Unstable under {c.Title} (lambda_cr < 1).", new(), new(), new());
                    activeFactor = bandWork;
                }

                for (int i = 0; i < nf; i++) rhsPerm[i] = fCombo[_perm[i]];
                _banded.SolveInPlace(activeFactor, rhsPerm);
                Array.Clear(uFull);
                for (int i = 0; i < nf; i++) uFull[FreeDofs[i]] = rhsPerm[_pos[i]];

                bool allDone = true;
                for (int i = 0; i < nm; i++)
                {
                    var e = Elements[i];
                    for (int a = 0; a < 6; a++) uGlob[a] = uFull[e.GlobalDofs[a]];
                    MatVec6(e.T, uGlob, uLoc);

                    double nVal = axialN[i];
                    double[] mf = memberForces[i];
                    for (int a = 0; a < 6; a++)
                    {
                        double sum = fefCombo[i][a];
                        for (int b = 0; b < 6; b++)
                            sum += (e.KLocal[a, b] - nVal * e.GLocal[a, b]) * uLoc[b];
                        if (!double.IsFinite(sum))
                            return new PDeltaAnalysisResult(false, $"Non-finite P-Delta forces under {c.Title}.", new(), new(), new());
                        mf[a] = sum;
                    }
                    nextN[i] = 0.5 * (mf[0] - mf[3]);
                    if (Math.Abs(nextN[i] - nVal) > 1e-5 * (1.0 + Math.Abs(nextN[i])))
                        allDone = false;
                }

                if (allDone) { converged = true; break; }
                Array.Copy(nextN, axialN, nm);
            }

            if (!converged)
                return new PDeltaAnalysisResult(false, $"P-Delta did not converge under {c.Title}.", new(), new(), new());

            ulsEnds[c.Lc] = memberForces;
        }

        // Elastic buckling factor lambda_cr for gravity ULS combinations (shift-invert power iteration on K^-1 Kg)
        var lamMap = new Dictionary<int, double>();
        if (computeBuckling && onlyUls is null)
        {
            bool is2026 = Model.Input.DesignCode == "2026";
            foreach (var c in ulsCombos)
            {
                if (!c.GravityOnly && !is2026) continue;
                var mf = ulsEnds[c.Lc];
                for (int i = 0; i < nm; i++) axialN[i] = 0.5 * (mf[i][0] - mf[i][3]);
                lamMap[c.Lc] = ComputeElasticBucklingFactor(axialN);
            }
        }

        // SLS linear displacements
        var slsDisp = new Dictionary<int, Dictionary<int, (double Ux, double Uy)>>(Model.Sls.Count);
        var uAcc = new double[TotalDofs];
        foreach (var c in Model.Sls)
        {
            Array.Clear(uAcc);
            foreach (var (lc, fac) in c.Pairs)
            {
                var up = uSlsPrim[lc];
                for (int i = 0; i < TotalDofs; i++) uAcc[i] += fac * up[i];
            }
            var dMap = new Dictionary<int, (double, double)>(NodeIds.Length);
            foreach (int nd in NodeIds)
            {
                int d = NodeDofOffset[nd];
                if (!double.IsFinite(uAcc[d]) || !double.IsFinite(uAcc[d + 1]))
                    return new PDeltaAnalysisResult(false, $"Non-finite service displacements under LC {c.Lc}.", new(), new(), new());
                dMap[nd] = (uAcc[d], uAcc[d + 1]);
            }
            slsDisp[c.Lc] = dMap;
        }

        return new PDeltaAnalysisResult(true, null, ulsEnds, slsDisp, lamMap);
    }

    /// <summary>
    /// Computes smallest positive elastic buckling load factor lambda_cr of K phi = lambda Kg(N) phi
    /// via Rayleigh-quotient power iteration on B = K^-1 Kg (reusing the pre-factored banded Cholesky _kFactor).
    /// </summary>
    private double ComputeElasticBucklingFactor(double[] axialN)
    {
        int nf = FreeDofs.Length;
        if (nf == 0) return double.PositiveInfinity;

        // Build Kg_ff upper band in RCM order
        double[] gBand = _banded.AllocateBand();
        for (int s = 0; s < _gScatter.Length; s++)
        {
            var (ei, off, coeff) = _gScatter[s];
            gBand[off] += axialN[ei] * coeff;
        }

        // Power iteration in RCM coordinates: y = Kg * v, w = K^-1 * y, mu = (v^T y) / (v^T K v)
        // Use a few deterministic starting vectors to avoid orthogonality to the dominant sway mode
        double bestMu = double.NegativeInfinity;
        var v = new double[nf];
        var y = new double[nf];
        var w = new double[nf];
        var kv = new double[nf];

        for (int seed = 0; seed < 2; seed++)
        {
            for (int i = 0; i < nf; i++)
            {
                int origDof = FreeDofs[_perm[i]];
                v[i] = seed == 0
                    ? (origDof % 3 == 0 ? 1.0 : 0.1 * Math.Sin(i + 1))   // sway-biased start
                    : Math.Cos(0.37 * (i + 1));                           // general start
            }
            Normalize(v);

            double muPrev = 0.0;
            for (int iter = 0; iter < 80; iter++)
            {
                _banded.MatVec(gBand, v, y);
                Array.Copy(y, w, nf);
                _banded.SolveInPlace(_kFactor, w);
                _banded.MatVec(_kBand, v, kv);

                double num = Dot(v, y);
                double den = Dot(v, kv);
                double mu = den > 0 ? num / den : 0.0;

                double normW = Math.Sqrt(Dot(w, w));
                if (normW < 1e-18) break;
                for (int i = 0; i < nf; i++) v[i] = w[i] / normW;

                if (iter > 5 && Math.Abs(mu - muPrev) <= 1e-10 * (1.0 + Math.Abs(mu)))
                {
                    bestMu = Math.Max(bestMu, mu);
                    break;
                }
                muPrev = mu;
                if (iter == 79) bestMu = Math.Max(bestMu, mu);
            }
        }

        return bestMu > 1e-12 ? 1.0 / bestMu : double.PositiveInfinity;
    }

    private void SolveWithFactor(double[] factor, double[] globalF, double[] globalU)
    {
        int nf = FreeDofs.Length;
        double[] rhs = new double[nf];
        for (int i = 0; i < nf; i++) rhs[i] = globalF[FreeDofs[_perm[i]]];
        _banded.SolveInPlace(factor, rhs);
        for (int i = 0; i < nf; i++) globalU[FreeDofs[i]] = rhs[_pos[i]];
    }

    private void AddMemberUdl(int elIdx, string dir, double w, double[] globalF, double[][] fef, double? endW = null)
    {
        var e = Elements[elIdx];
        var (gx, gy) = FrameModel.LoadVector(e.Member, dir, w);
        double qx = gx * e.Member.XHatX + gy * e.Member.XHatY;
        double qy = gx * e.Member.YHatX + gy * e.Member.YHatY;
        double L = e.Member.Length;
        double[] fRaw = { -qx * L / 2.0, -qy * L / 2.0, -qy * L * L / 12.0, -qx * L / 2.0, -qy * L / 2.0, qy * L * L / 12.0 };
        if (e.Tapered is not null)
        {
            var (gxEnd, gyEnd) = FrameModel.LoadVector(e.Member, dir, endW ?? w);
            fRaw = e.Tapered.FixedEndForces(qx, gxEnd * e.Member.XHatX + gyEnd * e.Member.XHatY,
                qy, gxEnd * e.Member.YHatX + gyEnd * e.Member.YHatY);
        }
        var (_, fe) = Condense(e.K0, fRaw, e.ReleasedLocalDofs);
        for (int a = 0; a < 6; a++) fef[elIdx][a] += fe[a];
        for (int a = 0; a < 6; a++)
        {
            double s = 0.0;
            for (int k = 0; k < 6; k++) s += e.T[k, a] * fe[k];
            globalF[e.GlobalDofs[a]] -= s;
        }
    }

    private static double[,] BuildLocalStiffness(double E, double A, double I, double L, double? asShear)
    {
        double ph = asShear.HasValue
            ? 12.0 * E * I / ((E / (2.0 * (1.0 + SteelConstants.Poisson))) * asShear.Value * L * L)
            : 0.0;
        double a = E * A / L;
        double b = E * I / (L * L * L * (1.0 + ph));
        double c = 6.0 * L * b;
        double d4 = (4.0 + ph) * L * L * b;
        double d2 = (2.0 - ph) * L * L * b;
        return new double[,]
        {
            {  a,     0,   0, -a,     0,   0 },
            {  0,  12*b,   c,  0, -12*b,   c },
            {  0,     c,  d4,  0,    -c,  d2 },
            { -a,     0,   0,  a,     0,   0 },
            {  0, -12*b,  -c,  0,  12*b,  -c },
            {  0,     c,  d2,  0,    -c,  d4 },
        };
    }

    private static double[,] BuildLocalGeometric(double L, bool hasRelease)
    {
        var g = new double[6, 6];
        if (!hasRelease)
        {
            double s = 1.0 / (30.0 * L);
            double[,] sub =
            {
                {  36,      3*L,   -36,      3*L },
                { 3*L,  4*L*L,  -3*L,   -L*L   },
                { -36,     -3*L,    36,     -3*L },
                { 3*L,   -L*L,  -3*L,  4*L*L   }
            };
            int[] map = { 1, 2, 4, 5 };
            for (int i = 0; i < 4; i++)
                for (int j = 0; j < 4; j++)
                    g[map[i], map[j]] = sub[i, j] * s;
        }
        else
        {
            g[1, 1] = 1.0 / L; g[1, 4] = -1.0 / L;
            g[4, 1] = -1.0 / L; g[4, 4] = 1.0 / L;
        }
        return g;
    }

    private static double[,] BuildTransform(FrameMember m)
    {
        var T = new double[6, 6];
        T[0, 0] = m.XHatX; T[0, 1] = m.XHatY;
        T[1, 0] = m.YHatX; T[1, 1] = m.YHatY;
        T[2, 2] = m.Zz;
        T[3, 3] = m.XHatX; T[3, 4] = m.XHatY;
        T[4, 3] = m.YHatX; T[4, 4] = m.YHatY;
        T[5, 5] = m.Zz;
        return T;
    }

    private static (double[,] K, double[] F) Condense(double[,] kIn, double[] fIn, int[] released)
    {
        var k = (double[,])kIn.Clone();
        var f = (double[])fIn.Clone();
        foreach (int r in released)
        {
            double krr = k[r, r];
            double fr = f[r];
            double[] kr = new double[6];
            for (int i = 0; i < 6; i++) kr[i] = k[i, r];
            for (int i = 0; i < 6; i++)
            {
                f[i] -= kr[i] * fr / krr;
                for (int j = 0; j < 6; j++)
                    k[i, j] -= kr[i] * kr[j] / krr;
            }
            for (int i = 0; i < 6; i++) { k[r, i] = 0.0; k[i, r] = 0.0; }
            f[r] = 0.0;
        }
        return (k, f);
    }

    private static double[,] MatMulAtBA(double[,] A, double[,] B)
    {
        var tmp = new double[6, 6];
        for (int i = 0; i < 6; i++)
            for (int j = 0; j < 6; j++)
            {
                double s = 0.0;
                for (int k = 0; k < 6; k++) s += B[i, k] * A[k, j];
                tmp[i, j] = s;
            }
        var res = new double[6, 6];
        for (int i = 0; i < 6; i++)
            for (int j = 0; j < 6; j++)
            {
                double s = 0.0;
                for (int k = 0; k < 6; k++) s += A[k, i] * tmp[k, j];
                res[i, j] = s;
            }
        return res;
    }

    private static void MatVec6(double[,] M, double[] x, double[] y)
    {
        for (int i = 0; i < 6; i++)
        {
            double s = 0.0;
            for (int j = 0; j < 6; j++) s += M[i, j] * x[j];
            y[i] = s;
        }
    }

    private static (int[] Perm, int[] Pos) ComputeRcmPermutation(int n, HashSet<int>[] adj)
    {
        var visited = new bool[n];
        var order = new List<int>(n);
        var queue = new Queue<int>();

        while (order.Count < n)
        {
            int start = -1, minDeg = int.MaxValue;
            for (int i = 0; i < n; i++)
            {
                if (!visited[i] && adj[i].Count < minDeg) { minDeg = adj[i].Count; start = i; }
            }
            visited[start] = true;
            queue.Enqueue(start);
            while (queue.Count > 0)
            {
                int u = queue.Dequeue();
                order.Add(u);
                foreach (int v in adj[u].Where(x => !visited[x]).OrderBy(x => adj[x].Count))
                {
                    visited[v] = true;
                    queue.Enqueue(v);
                }
            }
        }
        order.Reverse();
        int[] perm = order.ToArray();
        int[] pos = new int[n];
        for (int i = 0; i < n; i++) pos[perm[i]] = i;
        return (perm, pos);
    }

    private static double Dot(double[] a, double[] b)
    {
        double s = 0.0;
        for (int i = 0; i < a.Length; i++) s += a[i] * b[i];
        return s;
    }

    private static void Normalize(double[] v)
    {
        double norm = Math.Sqrt(Dot(v, v));
        if (norm > 0) for (int i = 0; i < v.Length; i++) v[i] /= norm;
    }
}

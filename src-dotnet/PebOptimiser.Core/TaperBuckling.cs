namespace PebOptimiser.Core;

public readonly record struct TaperSegment(double Length, double Da, double Db, double Tw, double Bf, double Tf);
public readonly record struct TaperCriticalResult(double Pcry, double Pcrz, double PcrT, double Mcr);

/// <summary>
/// Native C# (.NET 10) port of taper_buckling.py (IS 800:2026 Annex E-1.1 elastic critical actions
/// for fork-ended, doubly symmetric welded I runs with Nijgh & Veljkovic 2020 warping + flexible web).
/// Zero external solver dependencies: pure dense Cholesky + Jacobi symmetric eigensolver.
/// </summary>
public static class TaperBuckling
{
    // 5-point Gauss-Legendre nodes and weights on [-1, 1]
    private static readonly double[] GaussX =
    {
        -0.9061798459386640, -0.5384693101056831, 0.0, 0.5384693101056831, 0.9061798459386640
    };
    private static readonly double[] GaussW =
    {
        0.2369268850561891, 0.4786286704993665, 0.5688888888888889, 0.4786286704993665, 0.2369268850561891
    };

    public static TaperCriticalResult ComputeCritical(
        IReadOnlyList<TaperSegment> profile,
        int cells = 12,
        double E = Is800Engine.ESteel,
        bool centrePoint = false,
        bool flexible = true)
    {
        if (profile.Count == 0 || cells < 2 || !(E > 0 && double.IsFinite(E)))
            throw new ArgumentException("Invalid stability model");

        double totalL = 0.0;
        for (int i = 0; i < profile.Count; i++) totalL += profile[i].Length;

        var mesh = new List<(double x, double dx, double depth, double slope, double w, double b, double t)>();
        double x0 = 0.0;
        foreach (var seg in profile)
        {
            if (!(seg.Length > 0 && seg.Da - 2 * seg.Tf > 0 && seg.Db - 2 * seg.Tf > 0 && seg.Tw > 0 && seg.Bf > seg.Tw && seg.Tf > 0))
                throw new ArgumentException("Invalid tapered plate geometry");
            int n = Math.Max(1, (int)Math.Ceiling(cells * seg.Length / totalL - 1e-10));
            double dx = seg.Length / n;
            double slope = (seg.Db - seg.Da) / seg.Length;
            for (int i = 0; i < n; i++)
                mesh.Add((x0 + i * dx, dx, seg.Da + i * dx * slope, slope, seg.Tw, seg.Bf, seg.Tf));
            x0 += seg.Length;
        }

        int nCells = mesh.Count;
        int size = 2 * (nCells + 1);
        double poisson = Is800Engine.Poisson;

        double[,] kIy = new double[size, size];
        double[,] kIz = new double[size, size];
        double[,] kT = new double[size, size];
        double[,] kG = new double[size, size];
        double[,] gT = new double[size, size];
        double[,] gM = new double[size, size];
        double[,] kF = flexible ? new double[size, size] : new double[0, 0];
        double[,] mTrans = flexible ? new double[size, size] : new double[0, 0];
        double[,] mMix = flexible ? new double[size, size] : new double[0, 0];
        double[,] mLong = flexible ? new double[size, size] : new double[0, 0];

        Span<double> shp = stackalloc double[4];
        Span<double> grd = stackalloc double[4];
        Span<double> crv = stackalloc double[4];
        Span<double> wrp = stackalloc double[4];

        for (int cIdx = 0; cIdx < nCells; cIdx++)
        {
            var (xc, dx, depth0, slope, w, b, t) = mesh[cIdx];
            int d0 = 2 * cIdx;
            double plate = E * w * w * w / (12.0 * (1.0 - poisson * poisson));
            double gMod = E / (2.0 * (1.0 + poisson));
            double gjFlange = gMod * 2.0 * b * t * t * t / 3.0;

            for (int gp = 0; gp < 5; gp++)
            {
                double u = 0.5 * (GaussX[gp] + 1.0);
                double wt = 0.5 * GaussW[gp] * dx;
                double h = depth0 + slope * dx * u - t;
                double d = h - t;
                double area = 2.0 * b * t + w * d;
                double iy = (2.0 * t * b * b * b + d * w * w * w) / 12.0;
                double iz = b * t * (h * h + t * t / 3.0) / 2.0 + w * d * d * d / 12.0;
                double gj = gMod * (2.0 * b * t * t * t + d * w * w * w) / 3.0;
                double m = centrePoint ? 1.0 - Math.Abs(2.0 * (xc + dx * u) / totalL - 1.0) : 1.0;

                double u2 = u * u, u3 = u2 * u;
                shp[0] = 1.0 - 3.0 * u2 + 2.0 * u3;
                shp[1] = dx * u * (1.0 - u) * (1.0 - u);
                shp[2] = 3.0 * u2 - 2.0 * u3;
                shp[3] = dx * u2 * (u - 1.0);

                grd[0] = 6.0 * u * (u - 1.0) / dx;
                grd[1] = 1.0 - 4.0 * u + 3.0 * u2;
                grd[2] = 6.0 * u * (1.0 - u) / dx;
                grd[3] = 3.0 * u2 - 2.0 * u;

                crv[0] = (12.0 * u - 6.0) / (dx * dx);
                crv[1] = (6.0 * u - 4.0) / dx;
                crv[2] = (6.0 - 12.0 * u) / (dx * dx);
                crv[3] = (6.0 * u - 2.0) / dx;

                for (int a = 0; a < 4; a++)
                    wrp[a] = h * crv[a] + 2.0 * slope * grd[a];

                double wEiy = wt * E * iy;
                double wEiz = wt * E * iz;
                double wWarp = wt * E * t * b * b * b / 24.0;
                double wGj = wt * gj;
                double wGt = wt * (iy + iz) / area;
                double wGm = wt * m * m / (E * iy);

                for (int a = 0; a < 4; a++)
                {
                    int ra = d0 + a;
                    for (int bb = 0; bb < 4; bb++)
                    {
                        int cb = d0 + bb;
                        double cc = crv[a] * crv[bb];
                        double gg = grd[a] * grd[bb];
                        double ss = shp[a] * shp[bb];
                        kIy[ra, cb] += wEiy * cc;
                        kIz[ra, cb] += wEiz * cc;
                        kT[ra, cb] += wWarp * wrp[a] * wrp[bb] + wGj * gg;
                        kG[ra, cb] += wt * gg;
                        gT[ra, cb] += wGt * gg;
                        gM[ra, cb] += wGm * ss;
                        if (flexible)
                        {
                            kF[ra, cb] += wt * gjFlange * gg;
                            mTrans[ra, cb] += wt * (plate / h) * ss;
                            mMix[ra, cb] += wt * (plate * h) * gg;
                            mLong[ra, cb] += wt * (plate * h * h * h) * cc;
                        }
                    }
                }
            }
        }

        int nFree = size - 2;
        int[] free = new int[nFree];
        int fi = 0;
        for (int i = 0; i < size; i++)
            if (i != 0 && i != size - 2) free[fi++] = i;

        if (flexible)
        {
            double[,] common = new double[nFree, nFree];
            for (int r = 0; r < nFree; r++)
            {
                int rf = free[r];
                for (int c = 0; c < nFree; c++)
                {
                    int cf = free[c];
                    common[r, c] = kF[rf, cf] + 12.0 * mTrans[rf, cf] + 0.4 * mMix[rf, cf] + mLong[rf, cf] / 210.0;
                }
            }
            double[,] cholCommon = CholeskyDense(common);
            // Condense: kt -= kf[:, free] @ solve(common, kf[free, :])
            double[,] rhs = new double[nFree, size];
            for (int r = 0; r < nFree; r++)
                for (int c = 0; c < size; c++)
                    rhs[r, c] = kF[free[r], c];
            double[,] sol = SolveCholeskyMulti(cholCommon, rhs);
            for (int r = 0; r < size; r++)
                for (int c = 0; c < size; c++)
                {
                    double acc = 0.0;
                    for (int k = 0; k < nFree; k++) acc += kF[r, free[k]] * sol[k, c];
                    kT[r, c] -= acc;
                }

            if (centrePoint)
            {
                int jMid = nCells / 2;
                if (Math.Abs(mesh[jMid].x - totalL / 2.0) > 1e-6)
                    throw new ArgumentException("Centre load must coincide with a mesh node");
                int sysN = 2 * nFree;
                double[,] sys = new double[sysN, sysN];
                for (int r = 0; r < nFree; r++)
                {
                    int rf = free[r];
                    for (int c = 0; c < nFree; c++)
                    {
                        int cf = free[c];
                        double bow = kF[rf, cf] + 4.0 * mTrans[rf, cf] + (2.0 / 3.0) * mMix[rf, cf] + mLong[rf, cf] / 30.0;
                        double web = 0.8 * mTrans[rf, cf] + (4.0 / 105.0) * mMix[rf, cf] + mLong[rf, cf] / 630.0;
                        double crs = (2.0 / 15.0) * mMix[rf, cf] + mLong[rf, cf] / 140.0;
                        sys[r, c] = bow;
                        sys[r, nFree + c] = crs;
                        sys[nFree + r, c] = crs;
                        sys[nFree + r, nFree + c] = web;
                    }
                }
                double[] load = new double[sysN];
                double val = (mesh[jMid].depth - mesh[jMid].t) / totalL;
                load[2 * jMid - 1] = val;
                load[nFree + 2 * jMid - 1] = val / 4.0;
                double[,] cholSys = CholeskyDense(sys);
                double[] uSol = SolveCholeskyVec(cholSys, load);
                double dot = 0.0;
                for (int i = 0; i < sysN; i++) dot += load[i] * uSol[i];
                gM[2 * jMid, 2 * jMid] += dot;
            }
        }

        double pcry = MinGeneralizedEigenvalue(SliceFree(kIy, free), SliceFree(kG, free));
        double pcrz = MinGeneralizedEigenvalue(SliceFree(kIz, free), SliceFree(kG, free));
        double pcrt = MinGeneralizedEigenvalue(SliceFree(kT, free), SliceFree(gT, free));
        double mcr = Math.Sqrt(MinGeneralizedEigenvalue(SliceFree(kT, free), SliceFree(gM, free)));
        return new TaperCriticalResult(pcry, pcrz, pcrt, mcr);
    }

    private static double[,] SliceFree(double[,] a, int[] free)
    {
        int n = free.Length;
        double[,] res = new double[n, n];
        for (int r = 0; r < n; r++)
            for (int c = 0; c < n; c++)
                res[r, c] = a[free[r], free[c]];
        return res;
    }

    private static double[,] CholeskyDense(double[,] a)
    {
        int n = a.GetLength(0);
        double[,] l = new double[n, n];
        for (int i = 0; i < n; i++)
        {
            for (int j = 0; j <= i; j++)
            {
                double sum = a[i, j];
                for (int k = 0; k < j; k++) sum -= l[i, k] * l[j, k];
                if (i == j)
                {
                    if (!(sum > 0.0)) throw new InvalidOperationException("Singular stability matrix.");
                    l[i, j] = Math.Sqrt(sum);
                }
                else
                {
                    l[i, j] = sum / l[j, j];
                }
            }
        }
        return l;
    }

    private static double[] SolveCholeskyVec(double[,] l, double[] b)
    {
        int n = b.Length;
        double[] x = new double[n];
        for (int i = 0; i < n; i++)
        {
            double s = b[i];
            for (int k = 0; k < i; k++) s -= l[i, k] * x[k];
            x[i] = s / l[i, i];
        }
        for (int i = n - 1; i >= 0; i--)
        {
            double s = x[i];
            for (int k = i + 1; k < n; k++) s -= l[k, i] * x[k];
            x[i] = s / l[i, i];
        }
        return x;
    }

    private static double[,] SolveCholeskyMulti(double[,] l, double[,] b)
    {
        int n = b.GetLength(0), m = b.GetLength(1);
        double[,] x = new double[n, m];
        for (int col = 0; col < m; col++)
        {
            for (int i = 0; i < n; i++)
            {
                double s = b[i, col];
                for (int k = 0; k < i; k++) s -= l[i, k] * x[k, col];
                x[i, col] = s / l[i, i];
            }
            for (int i = n - 1; i >= 0; i--)
            {
                double s = x[i, col];
                for (int k = i + 1; k < n; k++) s -= l[k, i] * x[k, col];
                x[i, col] = s / l[i, i];
            }
        }
        return x;
    }

    /// <summary>
    /// Computes smallest positive eigenvalue lambda of K x = lambda G x (K SPD, G symmetric PSD)
    /// by factoring K = L L^T and finding the largest eigenvalue mu = 1/lambda of symmetric B = L^-1 G L^-T
    /// via cyclic Jacobi rotations (exact to machine precision for n <= 60).
    /// </summary>
    private static double MinGeneralizedEigenvalue(double[,] kMat, double[,] gMat)
    {
        int n = kMat.GetLength(0);
        double[,] l = CholeskyDense(kMat);
        // Solve L Y = G -> Y = L^-1 G
        double[,] y = new double[n, n];
        for (int c = 0; c < n; c++)
            for (int i = 0; i < n; i++)
            {
                double s = gMat[i, c];
                for (int k = 0; k < i; k++) s -= l[i, k] * y[k, c];
                y[i, c] = s / l[i, i];
            }
        // Solve L B = Y^T -> B = L^-1 G L^-T (symmetric)
        double[,] b = new double[n, n];
        for (int c = 0; c < n; c++)
            for (int i = 0; i < n; i++)
            {
                double s = y[c, i];
                for (int k = 0; k < i; k++) s -= l[i, k] * b[k, c];
                b[i, c] = s / l[i, i];
            }
        // Symmetrize cleanly
        for (int i = 0; i < n; i++)
            for (int j = i + 1; j < n; j++)
            {
                double avg = 0.5 * (b[i, j] + b[j, i]);
                b[i, j] = avg;
                b[j, i] = avg;
            }

        // Cyclic Jacobi eigensolver on symmetric B
        for (int sweep = 0; sweep < 50; sweep++)
        {
            double off = 0.0;
            for (int p = 0; p < n - 1; p++)
                for (int q = p + 1; q < n; q++)
                    off += b[p, q] * b[p, q];
            if (off < 1e-28) break;

            for (int p = 0; p < n - 1; p++)
            {
                for (int q = p + 1; q < n; q++)
                {
                    double apq = b[p, q];
                    if (Math.Abs(apq) < 1e-16) continue;
                    double tau = (b[q, q] - b[p, p]) / (2.0 * apq);
                    double t = tau >= 0 ? 1.0 / (tau + Math.Sqrt(1.0 + tau * tau))
                                        : -1.0 / (-tau + Math.Sqrt(1.0 + tau * tau));
                    double cRot = 1.0 / Math.Sqrt(1.0 + t * t);
                    double sRot = t * cRot;

                    double app = b[p, p], aqq = b[q, q];
                    b[p, p] = app - t * apq;
                    b[q, q] = aqq + t * apq;
                    b[p, q] = 0.0;
                    b[q, p] = 0.0;

                    for (int r = 0; r < n; r++)
                    {
                        if (r == p || r == q) continue;
                        double arp = b[r, p], arq = b[r, q];
                        b[r, p] = b[p, r] = cRot * arp - sRot * arq;
                        b[r, q] = b[q, r] = sRot * arp + cRot * arq;
                    }
                }
            }
        }

        double maxMu = double.NegativeInfinity;
        for (int i = 0; i < n; i++)
            if (b[i, i] > maxMu) maxMu = b[i, i];
        if (!(maxMu > 0.0) || double.IsNaN(maxMu))
            throw new InvalidOperationException("Invalid tapered buckling eigenvalue.");
        return 1.0 / maxMu;
    }
}

namespace PebOptimiser.Core;

/// <summary>
/// High-performance zero-allocation banded symmetric positive-definite (SPD) Cholesky solver
/// matching banded.py (upper band storage: ab[(u + i - j) * n + j] = A[i, j] for 0 <= j - i <= u).
/// </summary>
public sealed class BandedSpdSolver
{
    public int N { get; }
    public int HalfBandwidth { get; }

    public BandedSpdSolver(int n, int halfBandwidth)
    {
        if (n <= 0) throw new ArgumentOutOfRangeException(nameof(n));
        if (halfBandwidth < 0 || halfBandwidth >= n) throw new ArgumentOutOfRangeException(nameof(halfBandwidth));
        N = n;
        HalfBandwidth = halfBandwidth;
    }

    public double[] AllocateBand() => new double[(HalfBandwidth + 1) * N];

    public void AddUpper(double[] ab, int i, int j, double val)
    {
        if (i > j) (i, j) = (j, i);
        int k = j - i;
        if (k <= HalfBandwidth)
            ab[(HalfBandwidth - k) * N + j] += val;
    }

    /// <summary>
    /// In-place upper Cholesky factorization A = U^T U (LAPACK DPBTRF algorithm).
    /// Returns false if matrix is not positive definite.
    /// </summary>
    public bool FactorInPlace(double[] ab)
    {
        int n = N;
        int u = HalfBandwidth;
        for (int j = 0; j < n; j++)
        {
            int iStart = Math.Max(0, j - u);
            for (int i = iStart; i < j; i++)
            {
                double sum = ab[(u + i - j) * n + j];
                int kStart = Math.Max(0, j - u);
                for (int k = kStart; k < i; k++)
                    sum -= ab[(u + k - i) * n + i] * ab[(u + k - j) * n + j];
                ab[(u + i - j) * n + j] = sum / ab[u * n + i];
            }
            double diag = ab[u * n + j];
            for (int k = iStart; k < j; k++)
            {
                double v = ab[(u + k - j) * n + j];
                diag -= v * v;
            }
            if (!(diag > 0.0) || double.IsNaN(diag))
                return false;
            ab[u * n + j] = Math.Sqrt(diag);
        }
        return true;
    }

    /// <summary>
    /// Solves U^T U x = b in-place on rhs (LAPACK DPBTRS algorithm).
    /// </summary>
    public void SolveInPlace(ReadOnlySpan<double> factor, Span<double> rhs)
    {
        int n = N;
        int u = HalfBandwidth;
        // Forward substitution: U^T y = b
        for (int j = 0; j < n; j++)
        {
            double sum = rhs[j];
            int iStart = Math.Max(0, j - u);
            for (int i = iStart; i < j; i++)
                sum -= factor[(u + i - j) * n + j] * rhs[i];
            rhs[j] = sum / factor[u * n + j];
        }
        // Back substitution: U x = y
        for (int i = n - 1; i >= 0; i--)
        {
            double sum = rhs[i];
            int jEnd = Math.Min(n - 1, i + u);
            for (int j = i + 1; j <= jEnd; j++)
                sum -= factor[(u + i - j) * n + j] * rhs[j];
            rhs[i] = sum / factor[u * n + i];
        }
    }

    /// <summary>
    /// Computes y = A x for symmetric matrix A stored in upper band form.
    /// </summary>
    public void MatVec(ReadOnlySpan<double> ab, ReadOnlySpan<double> x, Span<double> y)
    {
        int n = N;
        int u = HalfBandwidth;
        for (int i = 0; i < n; i++) y[i] = ab[u * n + i] * x[i];
        for (int k = 1; k <= u; k++)
        {
            int rowOff = (u - k) * n;
            for (int i = 0; i < n - k; i++)
            {
                double d = ab[rowOff + i + k];
                y[i] += d * x[i + k];
                y[i + k] += d * x[i];
            }
        }
    }
}

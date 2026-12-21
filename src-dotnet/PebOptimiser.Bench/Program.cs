using System.Diagnostics;
using System.Globalization;
using PebOptimiser.Core;

CultureInfo.CurrentCulture = CultureInfo.InvariantCulture;

// 1. Parity print for cross-check with Python
var p = new Plates(0.010, 0.200, 0.012);
var cap = Is800Engine.ComputeCapacities2007(0.424, p, 250.0, 3.0, 3.0, 3.0, 3.0);
var rSample = Is800Engine.EvaluateRatios2007(in cap, 440.0, 120.0, 100.0);
Console.WriteLine($"PARITY_2007 cls={rSample.Cls:F12} shear={rSample.Shear:F12} sec={rSample.Section:F12} bend={rSample.Bending:F12} lin={rSample.Linear:F12} by={rSample.BucklingY:F12} bz={rSample.BucklingZ:F12}");

// Warmup JIT
for (int i = 0; i < 1000; i++) _ = Is800Engine.EvaluateRatios2007(in cap, 440.0, 120.0, 100.0);

// 2. Benchmark A: 500,000 IS 800:2007 station evaluations (precomputed capacities)
const int nEvals = 500_000;
double acc = 0.0;
var sw = Stopwatch.StartNew();
for (int i = 0; i < nEvals; i++)
{
    double nVal = 100.0 + (i % 500);
    double vVal = 50.0 + (i % 200);
    double mVal = 80.0 + (i % 300);
    var r = Is800Engine.EvaluateRatios2007(in cap, nVal, vVal, mVal);
    acc += r.Max;
}
sw.Stop();
Console.WriteLine($"BENCH_IS800_EVAL_1T n={nEvals} ms={sw.Elapsed.TotalMilliseconds:F2} checksum={acc:F4}");

// Multi-threaded Parallel.For over 500,000 station checks
double accPar = 0.0;
object gate = new();
sw.Restart();
Parallel.For(0, nEvals, () => 0.0, (i, _, local) =>
{
    double nVal = 100.0 + (i % 500);
    double vVal = 50.0 + (i % 200);
    double mVal = 80.0 + (i % 300);
    return local + Is800Engine.EvaluateRatios2007(in cap, nVal, vVal, mVal).Max;
}, local => { lock (gate) accPar += local; });
sw.Stop();
Console.WriteLine($"BENCH_IS800_EVAL_MT n={nEvals} ms={sw.Elapsed.TotalMilliseconds:F2} checksum={accPar:F4}");

// 3. Benchmark B: 5,000 Banded SPD Cholesky factor+solve (n=150 DOFs, half-bandwidth u=12)
const int nDof = 150, bw = 12, nSolves = 5_000;
var solver = new BandedSpdSolver(nDof, bw);
var abBase = solver.AllocateBand();
for (int i = 0; i < nDof; i++)
{
    solver.AddUpper(abBase, i, i, 40.0);
    for (int k = 1; k <= bw && i + k < nDof; k++)
        solver.AddUpper(abBase, i, i + k, -1.0 / k);
}
var abWork = new double[abBase.Length];
var rhs = new double[nDof];
double solCheck = 0.0;
// Warmup
Array.Copy(abBase, abWork, abBase.Length);
solver.FactorInPlace(abWork);
solver.SolveInPlace(abWork, rhs);

sw.Restart();
for (int iter = 0; iter < nSolves; iter++)
{
    Array.Copy(abBase, abWork, abBase.Length);
    for (int i = 0; i < nDof; i++) rhs[i] = 1.0 + (iter & 7);
    solver.FactorInPlace(abWork);
    solver.SolveInPlace(abWork, rhs);
    solCheck += rhs[nDof / 2];
}
sw.Stop();
Console.WriteLine($"BENCH_BANDED_SPD n={nSolves} dof={nDof} bw={bw} ms={sw.Elapsed.TotalMilliseconds:F2} checksum={solCheck:F4}");

// 4. Benchmark C: All 12 Andrade (2007) tapered flexible-web buckling eigenproblems (24 cells)
double[] spans = { 6.0, 9.0, 12.0 };
double[] hs = { 0.24, 0.36, 0.48, 0.60 };
// Warmup
_ = TaperBuckling.ComputeCritical(
    new[] { new TaperSegment(3.0, 0.2527, 0.6127, 0.0095, 0.15, 0.0127),
            new TaperSegment(3.0, 0.6127, 0.2527, 0.0095, 0.15, 0.0127) },
    cells: 24, E: 210e6, centrePoint: true, flexible: true);

double mcrSum = 0.0;
sw.Restart();
foreach (double span in spans)
{
    foreach (double h in hs)
    {
        double endD = h + 0.0127, midD = 0.6 + 0.0127;
        var res = TaperBuckling.ComputeCritical(
            new[] { new TaperSegment(span / 2.0, endD, midD, 0.0095, 0.15, 0.0127),
                    new TaperSegment(span / 2.0, midD, endD, 0.0095, 0.15, 0.0127) },
            cells: 24, E: 210e6, centrePoint: true, flexible: true);
        mcrSum += res.Mcr;
    }
}
sw.Stop();
Console.WriteLine($"BENCH_TAPER_12 cases=12 cells=24 ms={sw.Elapsed.TotalMilliseconds:F2} mcr_sum={mcrSum:F6}");

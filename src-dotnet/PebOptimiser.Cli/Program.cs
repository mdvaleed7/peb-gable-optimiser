using System.Globalization;
using PebOptimiser.Core.Model;
using PebOptimiser.Core.Optimisation;
using PebOptimiser.Core.Staad;

CultureInfo.CurrentCulture = CultureInfo.InvariantCulture;

string mode = "check";
bool singleSpan = true;
double spanM = 20.0;
string? exportDir = null;
int? workers = null;
int shakePasses = 1;
bool runStaad = false;
int bucklingSteps = 15;

for (int i = 0; i < args.Length; i++)
{
    switch (args[i])
    {
        case "--check": mode = "check"; break;
        case "--optimise": mode = "optimise"; break;
        case "--single-span":
            singleSpan = true;
            if (i + 1 < args.Length && double.TryParse(args[i + 1], NumberStyles.Float, CultureInfo.InvariantCulture, out double s))
            { spanM = s; i++; }
            break;
        case "--two-span": singleSpan = false; break;
        case "--export-std":
            if (i + 1 < args.Length) exportDir = args[++i];
            break;
        case "--staad-verify":
            runStaad = true;
            if (i + 1 < args.Length && !args[i + 1].StartsWith("--")) exportDir = args[++i];
            break;
        case "--workers":
            if (i + 1 < args.Length && int.TryParse(args[i + 1], out int w)) { workers = w; i++; }
            break;
        case "--buckling-maxsteps":
            if (i + 1 >= args.Length || !int.TryParse(args[++i], out bucklingSteps) || bucklingSteps is < 1 or > 100)
            {
                Console.Error.WriteLine("--buckling-maxsteps requires an integer from 1 to 100.");
                return 2;
            }
            break;
        case "--shake":
            if (i + 1 < args.Length && int.TryParse(args[i + 1], out int sh)) { shakePasses = sh; i++; }
            break;
        case "--help":
        case "-h":
            Console.WriteLine("PebOptimiser.Cli (.NET 10) — Native C# PEB Frame Model, Optimiser & STAAD.Pro Exporter");
            Console.WriteLine("Usage: PebOptimiser.Cli [--check | --optimise] [--two-span | --single-span <m>] [--workers <N>] [--shake <N>] [--buckling-maxsteps <1..100>] [--export-std <dir>] [--staad-verify <dir>]");
            return 0;
    }
}

var inp = singleSpan
    ? PebOptimiserInput.CreateSingleSpanPortal(spanM, spanM * 2.0, 7.0, 0.1)
    : PebOptimiserInput.CreateDefaultTwoSpanDemo();

inp.BucklingMaxSteps = bucklingSteps;
try { inp.Validate(); }
catch (ArgumentException ex) { Console.Error.WriteLine($"NOT ASSESSED: {ex.Message}"); return 2; }
if (runStaad && string.IsNullOrWhiteSpace(exportDir))
{
    Console.Error.WriteLine("--staad-verify requires a working folder.");
    return 2;
}
PebDesign activeDesign = inp.Seed;
PebEvaluationResult eval;

if (mode == "optimise")
{
    Console.WriteLine($"Optimising {inp.Name} (spans=[{string.Join(", ", inp.Spans)}] m, eave={inp.EaveHeight} m, IS 800:{inp.DesignCode})...");
    var opt = PebSearchOptimiser.Optimise(inp, log: Console.WriteLine, shakePasses: shakePasses, maxParallelism: workers);
    activeDesign = opt.Design;
    eval = opt.Evaluation;
    Console.WriteLine($"OPTIMISED: ok={eval.Ok} weight={eval.WeightKg:F2} kg maxDC={eval.MaxRatio:F4} lam_cr={eval.LamCrGravity:F3} evals={opt.FullEvaluations}+{opt.ScreenedEvaluations} time={opt.ElapsedSeconds:F3} s");
}
else
{
    eval = PebEvaluator.Evaluate(inp, activeDesign, computeBuckling: true);
    var gov = eval.Rows.OrderByDescending(r => r.Ratio).FirstOrDefault();
    Console.WriteLine($"CHECK {inp.Name}: ok={eval.Ok} weight={eval.WeightKg:F2} kg maxDC={eval.MaxRatio:F4} ({gov?.Line} {gov?.Check}) lam_cr={eval.LamCrGravity:F3}");
}

if (!string.IsNullOrEmpty(exportDir) && eval.Model is not null)
{
    var paths = StdExporter.ExportDesignSuite(
        eval.Model, Path.Combine(exportDir, $"peb_{Guid.NewGuid():N}"), inp.FlyEvery, inp.Limits.DcTarget,
        inp.Limits.RafterDefl, inp.Limits.EaveDrift,
        eval.WeldedLx, eval.StiffenerLayout, includeForcePrints: true);
    Console.WriteLine($"Exported STAAD.Pro suite to: {Path.GetDirectoryName(paths.UlsPath)}");
    Console.WriteLine($"  ULS:      {paths.UlsPath}");
    if (paths.Mth1Path is not null) Console.WriteLine($"  MTH1:     {paths.Mth1Path}");
    Console.WriteLine($"  SLS:      {paths.SlsPath}");
    Console.WriteLine($"  BUCKLING: {paths.BucklingPath}");

    if (runStaad)
    {
        Console.WriteLine("Running headless STAAD.Pro verification (SProStaad.exe)...");
        var ulsRun = HeadlessStaadRunner.RunStd(paths.UlsPath);
        var slsRun = HeadlessStaadRunner.RunStd(paths.SlsPath);
        Console.WriteLine($"STAAD ULS complete in {ulsRun.Elapsed.TotalSeconds:F1} s ({ulsRun.MemberEndForces.Count} force pairs, {ulsRun.CodeChecks.Count} code checks)");
        Console.WriteLine($"STAAD SLS complete in {slsRun.Elapsed.TotalSeconds:F1} s ({slsRun.JointDisplacements.Count} displacements)");
        var evidence = StaadScreening.Assess(eval.Model, paths, ulsRun, slsRun, inp.Limits.DcTarget);
        Console.WriteLine($"{evidence.Title}: {evidence.Detail}");
        return evidence.HasFailure ? 1 : 2;
    }
}

return eval.Ok ? 0 : 1;

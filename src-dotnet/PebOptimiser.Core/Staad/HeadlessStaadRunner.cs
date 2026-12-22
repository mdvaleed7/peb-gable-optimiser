using System.Diagnostics;

namespace PebOptimiser.Core.Staad;

public sealed record HeadlessStaadRunResult(
    string StdPath,
    string AnlPath,
    TimeSpan Elapsed,
    string AnlText,
    IReadOnlyList<string> DivergenceWarnings,
    IReadOnlyDictionary<(int MemberId, int LoadCase), MemberEndForcePair> MemberEndForces,
    IReadOnlyDictionary<(int JointId, int LoadCase), JointDisplacement2D> JointDisplacements,
    IReadOnlyDictionary<int, CodeCheckResult> CodeChecks,
    IReadOnlyList<BucklingFactorLine> BucklingFactors);

/// <summary>
/// Discovers and invokes Bentley STAAD.Pro's headless solver (SProStaad.exe STAAD &lt;file.std&gt; /h)
/// without launching the STAAD.Pro GUI, then validates and parses the generated .ANL output.
/// Matches optimiser.py engine() and _run() semantics.
/// </summary>
public static class HeadlessStaadRunner
{
    public const string EngineEnvVar = "PEB_STAAD_EXE";

    private static readonly string[] KnownEnginePaths =
    {
        @"C:\Program Files\Bentley\Engineering\STAAD.Pro 2026\STAAD\SProStaad\SProStaad.exe",
        @"C:\Program Files\Bentley\Engineering\STAAD.Pro 2025\STAAD\SProStaad\SProStaad.exe",
        @"C:\Program Files\Bentley\Engineering\STAAD.Pro 2024\STAAD\SProStaad\SProStaad.exe",
        @"C:\Program Files\Bentley\StaadPro\STAAD\SProStaad\SProStaad.exe",
    };

    /// <summary>
    /// Locates SProStaad.exe using: explicit override -> PEB_STAAD_EXE env var ->
    /// known Bentley paths -> newest matching executable under Program Files\Bentley.
    /// </summary>
    public static string FindEngine(string? explicitOverride = null, string? bentleySearchRoot = null)
    {
        var candidates = new List<string>();
        if (!string.IsNullOrWhiteSpace(explicitOverride))
            candidates.Add(explicitOverride);

        string? envPath = Environment.GetEnvironmentVariable(EngineEnvVar);
        if (!string.IsNullOrWhiteSpace(envPath))
            candidates.Add(envPath);

        candidates.AddRange(KnownEnginePaths);

        foreach (string c in candidates)
        {
            if (File.Exists(c))
                return Path.GetFullPath(c);
        }

        string root = bentleySearchRoot ?? Path.Combine(
            Environment.GetFolderPath(Environment.SpecialFolder.ProgramFiles), "Bentley");
        if (Directory.Exists(root))
        {
            try
            {
                var found = Directory
                    .EnumerateFiles(root, "SProStaad.exe", SearchOption.AllDirectories)
                    .OrderByDescending(p => p, StringComparer.OrdinalIgnoreCase)
                    .FirstOrDefault();
                if (found is not null)
                    return Path.GetFullPath(found);
            }
            catch (UnauthorizedAccessException)
            {
                // Ignore restricted directories under Program Files
            }
        }

        throw new FileNotFoundException(
            $"SProStaad.exe not found. Install STAAD.Pro or set environment variable {EngineEnvVar} to the full path of SProStaad.exe.");
    }

    /// <summary>
    /// Executes SProStaad.exe headlessly on a .std file, checks completion and solver errors,
    /// and returns parsed forces, displacements, IS 800 code checks, and buckling factors.
    /// </summary>
    public static HeadlessStaadRunResult RunStd(
        string stdPath,
        string? explicitEnginePath = null,
        TimeSpan? timeout = null,
        CancellationToken cancellationToken = default)
    {
        string fullStd = Path.GetFullPath(stdPath);
        if (!File.Exists(fullStd))
            throw new FileNotFoundException($"STAAD input file not found: {fullStd}", fullStd);

        string engineExe = FindEngine(explicitEnginePath);
        string workDir = Path.GetDirectoryName(fullStd)
            ?? throw new InvalidOperationException($"Cannot determine directory of '{fullStd}'.");
        string fileName = Path.GetFileName(fullStd);
        string anlPath = Path.ChangeExtension(fullStd, ".ANL");

        if (File.Exists(anlPath))
            throw new IOException($"Existing STAAD output '{anlPath}' was not replaced. Use a fresh working folder.");

        var psi = new ProcessStartInfo
        {
            FileName = engineExe,
            WorkingDirectory = workDir,
            UseShellExecute = false,
            CreateNoWindow = true,
            RedirectStandardOutput = true,
            RedirectStandardError = true,
        };
        psi.ArgumentList.Add("STAAD");
        psi.ArgumentList.Add(fileName);
        psi.ArgumentList.Add("/h");

        TimeSpan limit = timeout ?? TimeSpan.FromMinutes(30);
        if (limit <= TimeSpan.Zero || limit.TotalMilliseconds > int.MaxValue)
            throw new ArgumentOutOfRangeException(nameof(timeout), "Timeout must be positive and at most Int32.MaxValue milliseconds.");
        cancellationToken.ThrowIfCancellationRequested();
        var sw = Stopwatch.StartNew();
        using var proc = Process.Start(psi)
            ?? throw new InvalidOperationException($"Failed to launch headless STAAD engine '{engineExe}'.");

        WaitForExitAndDrainAsync(proc, limit, cancellationToken).GetAwaiter().GetResult();
        sw.Stop();
        if (proc.ExitCode != 0)
            throw new InvalidOperationException($"STAAD engine exited with status {proc.ExitCode} on '{fileName}'. Check the isolated run or license availability without changing the application configuration.");

        if (!File.Exists(anlPath))
            throw new InvalidOperationException($"STAAD produced no '{Path.GetFileName(anlPath)}'; open '{fileName}' in STAAD.Pro to diagnose.");

        string anlText = File.ReadAllText(anlPath);
        var divergence = StaadAnlParser.ValidateAnalysisCompletion(anlText, Path.GetFileName(anlPath));

        return new HeadlessStaadRunResult(
            fullStd,
            anlPath,
            sw.Elapsed,
            anlText,
            divergence,
            StaadAnlParser.ParseForces(anlText),
            StaadAnlParser.ParseDisplacements(anlText),
            StaadAnlParser.ParseCodeCheck(anlText),
            StaadAnlParser.ParseBucklingFactors(anlText));
    }

    // STAAD may write more than the OS pipe buffers. Drain both streams at once, without
    // accumulating output in memory. The .ANL file remains the engineering evidence.
    internal static async Task WaitForExitAndDrainAsync(Process process, TimeSpan limit, CancellationToken token)
    {
        using var timeout = new CancellationTokenSource(limit);
        using var combined = CancellationTokenSource.CreateLinkedTokenSource(token, timeout.Token);
        var ct = combined.Token;
        // Some stream implementations cannot cancel an outstanding OS read until the
        // writer exits; WaitAsync independently bounds the combined wait.
        Task stdout = process.StandardOutput.BaseStream.CopyToAsync(Stream.Null, ct);
        Task stderr = process.StandardError.BaseStream.CopyToAsync(Stream.Null, ct);
        Task exit = process.WaitForExitAsync(ct);
        try
        {
            await Task.WhenAll(stdout, stderr, exit).WaitAsync(ct).ConfigureAwait(false);
        }
        catch (OperationCanceledException)
        {
            if (!process.HasExited)
            {
                try { process.Kill(entireProcessTree: true); }
                catch (InvalidOperationException) { /* process already exited */ }
                catch (System.ComponentModel.Win32Exception) { /* best-effort cleanup */ }
            }
            token.ThrowIfCancellationRequested();
            throw new TimeoutException($"STAAD engine did not exit and drain its output within {limit.TotalSeconds:G} s.");
        }
    }
}

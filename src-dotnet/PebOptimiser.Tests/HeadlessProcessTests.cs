using System.Diagnostics;
using PebOptimiser.Core.Staad;
using Xunit;

namespace PebOptimiser.Tests;

public class HeadlessProcessTests
{
    private static Process StartFixture(string unixScript, string windowsScript)
    {
        bool windows = OperatingSystem.IsWindows();
        var psi = new ProcessStartInfo(windows ? "powershell.exe" : "/bin/sh")
        {
            UseShellExecute = false,
            CreateNoWindow = true,
            RedirectStandardOutput = true,
            RedirectStandardError = true
        };
        string[] args = windows
            ? new[] { "-NoLogo", "-NoProfile", "-NonInteractive", "-Command", windowsScript }
            : new[] { "-c", unixScript };
        foreach (var arg in args) psi.ArgumentList.Add(arg);
        return Process.Start(psi) ?? throw new InvalidOperationException("Could not start test process.");
    }

    [Fact]
    public async Task BothOutputStreamsCanExceedTheOperatingSystemPipeBuffer()
    {
        using var proc = StartFixture(
            "head -c 1048576 /dev/zero; head -c 1048576 /dev/zero >&2",
            "[Console]::Out.Write(('o' * 1048576)); [Console]::Error.Write(('e' * 1048576))");
        await HeadlessStaadRunner.WaitForExitAndDrainAsync(proc, TimeSpan.FromSeconds(20), CancellationToken.None);
        Assert.Equal(0, proc.ExitCode);
    }

    [Fact]
    public async Task TimeoutTerminatesTheOwnedProcess()
    {
        using var proc = StartFixture("sleep 60", "Start-Sleep -Seconds 60");
        await Assert.ThrowsAsync<TimeoutException>(() =>
            HeadlessStaadRunner.WaitForExitAndDrainAsync(proc, TimeSpan.FromMilliseconds(300), CancellationToken.None));
        Assert.True(proc.WaitForExit(5000));
    }

    [Fact]
    public async Task CallerCancellationTerminatesTheOwnedProcess()
    {
        using var proc = StartFixture("sleep 60", "Start-Sleep -Seconds 60");
        using var cts = new CancellationTokenSource(TimeSpan.FromMilliseconds(300));
        await Assert.ThrowsAnyAsync<OperationCanceledException>(() =>
            HeadlessStaadRunner.WaitForExitAndDrainAsync(proc, TimeSpan.FromSeconds(20), cts.Token));
        Assert.True(proc.WaitForExit(5000));
    }
}

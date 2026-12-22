using System.Reflection;
using System.Runtime.InteropServices;
using System.Runtime.Versioning;

namespace PebOptimiser.Core.Staad;

/// <summary>
/// Mockable OpenSTAAD COM interface (mirrors openstaad_runner.py and Bentley OpenSTAAD Output API).
/// All returned numerical values are in the model's BASE units (Metric: m, kN, rad; English: in, kip, rad).
/// </summary>
public interface IOpenStaadClient : IDisposable
{
    bool IsConnected { get; }
    bool AttachToRunning(out string message);
    void Detach();

    void OpenFile(string stdPath);
    void SetSilentMode(bool silent);

    /// <summary>
    /// Runs STAAD solver via AnalyzeEx(silent, hidden, wait). Returns STAAD status:
    /// 2=OK, 3=warnings, 4=errors, -1=terminated. Falls back to Analyze() on older builds.
    /// </summary>
    int AnalyzeEx(int silent = 1, int hidden = 1, int wait = 1);

    bool AreResultsAvailable();
    string GetBaseUnit();

    /// <summary>Output.GetMemberEndForces(memberId, end [0=Start, 1=End], loadCase, forces[6], local [0=Local, 1=Global]).</summary>
    double[] GetMemberEndForces(int memberId, int end, int loadCase, int localOrGlobal = 0);

    /// <summary>Output.GetSupportReactions(nodeId, loadCase, reactions[6]) in global axes.</summary>
    double[] GetSupportReactions(int nodeId, int loadCase);

    /// <summary>Output.GetNodeDisplacements(nodeId, loadCase, disp[6]) in base units.</summary>
    double[] GetNodeDisplacements(int nodeId, int loadCase);

    /// <summary>Output.GetMemberSteelDesignRatio(memberId). Returns -999 if not designed, -1 if no analysis.</summary>
    double GetMemberSteelDesignRatio(int memberId);

    /// <summary>Output.GetBucklingFactor(modeNo) (1-based mode index).</summary>
    double GetBucklingFactor(int modeNo);
}

/// <summary>
/// Native C# (.NET 10) late-bound Windows COM client for Bentley STAAD.Pro (StaadPro.OpenSTAAD).
/// Eliminates Python comtypes ctypes SAFEARRAY hacks by passing native ByRef double[6] arrays via ParameterModifier.
/// Never terminates a user-owned STAAD.Pro process on Detach() or Dispose().
/// </summary>
public sealed class OpenStaadComClient : IOpenStaadClient
{
    public const string ProgId = "StaadPro.OpenSTAAD";

    private object? _root;
    private object? _output;

    public bool IsConnected => _root is not null && _output is not null;

    [SupportedOSPlatform("windows")]
    [DllImport("ole32.dll", CharSet = CharSet.Unicode)]
    private static extern int CLSIDFromProgID(string lpszProgID, out Guid pclsid);

    [SupportedOSPlatform("windows")]
    [DllImport("oleaut32.dll")]
    private static extern int GetActiveObject(ref Guid rclsid, IntPtr pvReserved, [MarshalAs(UnmanagedType.IUnknown)] out object ppunk);

    public bool AttachToRunning(out string message)
    {
        if (IsConnected)
        {
            message = "Already attached to running STAAD.Pro instance.";
            return true;
        }
        if (!OperatingSystem.IsWindows())
        {
            message = "OpenSTAAD COM automation is only available on Windows.";
            return false;
        }
        try
        {
            int hrClsid = CLSIDFromProgID(ProgId, out Guid clsid);
            if (hrClsid != 0)
            {
                message = $"OpenSTAAD ProgID '{ProgId}' is not registered (HRESULT 0x{hrClsid:X8}).";
                return false;
            }
            int hrObj = GetActiveObject(ref clsid, IntPtr.Zero, out object root);
            if (hrObj != 0 || root is null)
            {
                message = "No running STAAD.Pro instance found. Open STAAD.Pro first.";
                return false;
            }
            _root = root;
            _output = root.GetType().InvokeMember("Output", BindingFlags.GetProperty, null, root, null);
            if (_output is null)
            {
                Detach();
                message = "Attached to StaadPro.OpenSTAAD, but Output sub-interface was null.";
                return false;
            }
            message = "Attached to running STAAD.Pro instance.";
            return true;
        }
        catch (Exception ex)
        {
            Detach();
            message = $"Failed to attach to OpenSTAAD: {ex.Message}";
            return false;
        }
    }

    public void Detach()
    {
        // Release COM wrappers only — never call Quit/Exit on a user-owned STAAD.Pro window.
        if (OperatingSystem.IsWindows())
        {
            if (_output is not null && Marshal.IsComObject(_output))
                Marshal.ReleaseComObject(_output);
            if (_root is not null && Marshal.IsComObject(_root))
                Marshal.ReleaseComObject(_root);
        }
        _output = null;
        _root = null;
    }

    public void Dispose() => Detach();

    private object RequireRoot() => _root ?? throw new InvalidOperationException("Not attached to STAAD.Pro. Call AttachToRunning() first.");
    private object RequireOutput() => _output ?? throw new InvalidOperationException("Not attached to STAAD.Pro Output interface.");

    public void OpenFile(string stdPath)
    {
        string full = Path.GetFullPath(stdPath);
        object root = RequireRoot();
        root.GetType().InvokeMember("OpenSTAADFile", BindingFlags.InvokeMethod, null, root, new object[] { full });
    }

    public void SetSilentMode(bool silent)
    {
        object root = RequireRoot();
        try
        {
            root.GetType().InvokeMember("SetSilentMode", BindingFlags.InvokeMethod, null, root, new object[] { silent ? 1 : 0 });
        }
        catch
        {
            // Some older STAAD builds omit SetSilentMode; ignore gracefully.
        }
    }

    public int AnalyzeEx(int silent = 1, int hidden = 1, int wait = 1)
    {
        object root = RequireRoot();
        try
        {
            object? ret = root.GetType().InvokeMember("AnalyzeEx", BindingFlags.InvokeMethod, null, root, new object[] { silent, hidden, wait });
            return ret is null ? 2 : Convert.ToInt32(ret);
        }
        catch (MissingMethodException)
        {
            root.GetType().InvokeMember("Analyze", BindingFlags.InvokeMethod, null, root, null);
            return 2;
        }
    }

    public bool AreResultsAvailable()
    {
        object output = RequireOutput();
        object? ret = output.GetType().InvokeMember("AreResultsAvailable", BindingFlags.InvokeMethod, null, output, null);
        return ret is not null && Convert.ToBoolean(ret);
    }

    public string GetBaseUnit()
    {
        object root = RequireRoot();
        object? ret = root.GetType().InvokeMember("GetBaseUnit", BindingFlags.InvokeMethod, null, root, null);
        return ret switch
        {
            int code => code == 1 ? "English" : "Metric",
            string s => s,
            _ => "Metric"
        };
    }

    public double[] GetMemberEndForces(int memberId, int end, int loadCase, int localOrGlobal = 0)
    {
        if (end is not (0 or 1)) throw new ArgumentOutOfRangeException(nameof(end), "end must be 0 (Start) or 1 (End).");
        if (localOrGlobal is not (0 or 1)) throw new ArgumentOutOfRangeException(nameof(localOrGlobal), "localOrGlobal must be 0 (Local) or 1 (Global).");

        object output = RequireOutput();
        var forces = new double[6];
        object?[] args = { memberId, end, loadCase, forces, localOrGlobal };
        var mods = new ParameterModifier(5);
        mods[3] = true;
        output.GetType().InvokeMember("GetMemberEndForces", BindingFlags.InvokeMethod, null, output, args, new[] { mods }, null, null);
        return Copy6(args[3]);
    }

    public double[] GetSupportReactions(int nodeId, int loadCase)
    {
        object output = RequireOutput();
        var reactions = new double[6];
        object?[] args = { nodeId, loadCase, reactions };
        var mods = new ParameterModifier(3);
        mods[2] = true;
        output.GetType().InvokeMember("GetSupportReactions", BindingFlags.InvokeMethod, null, output, args, new[] { mods }, null, null);
        return Copy6(args[2]);
    }

    public double[] GetNodeDisplacements(int nodeId, int loadCase)
    {
        object output = RequireOutput();
        var disp = new double[6];
        object?[] args = { nodeId, loadCase, disp };
        var mods = new ParameterModifier(3);
        mods[2] = true;
        output.GetType().InvokeMember("GetNodeDisplacements", BindingFlags.InvokeMethod, null, output, args, new[] { mods }, null, null);
        return Copy6(args[2]);
    }

    public double GetMemberSteelDesignRatio(int memberId)
    {
        object output = RequireOutput();
        object? ret = output.GetType().InvokeMember("GetMemberSteelDesignRatio", BindingFlags.InvokeMethod, null, output, new object[] { memberId });
        return ret is null ? -999.0 : Convert.ToDouble(ret);
    }

    public double GetBucklingFactor(int modeNo)
    {
        object output = RequireOutput();
        object? ret = output.GetType().InvokeMember("GetBucklingFactor", BindingFlags.InvokeMethod, null, output, new object[] { modeNo });
        return ret is null ? double.NaN : Convert.ToDouble(ret);
    }

    /// <summary>
    /// High-level workflow helper: opens a .std model, enables silent mode, executes AnalyzeEx,
    /// refuses to read Output getters if AnalyzeEx returned errors (4) or terminated (-1)
    /// (avoiding STAAD's misleading "COMError: Memory is locked"), and polls AreResultsAvailable.
    /// </summary>
    public static int OpenAndAnalyzeSafe(IOpenStaadClient client, string stdPath, TimeSpan? timeout = null, TimeSpan? pollInterval = null)
    {
        client.OpenFile(stdPath);
        client.SetSilentMode(true);
        try
        {
            int status = client.AnalyzeEx(silent: 1, hidden: 1, wait: 1);
            if (status is 4 or -1)
                throw new InvalidOperationException(
                    $"STAAD.Pro AnalyzeEx failed on '{Path.GetFileName(stdPath)}' with status {status} (4=errors, -1=terminated). Refusing to query locked Output results.");

            DateTime deadline = DateTime.UtcNow + (timeout ?? TimeSpan.FromMinutes(15));
            TimeSpan poll = pollInterval ?? TimeSpan.FromMilliseconds(250);
            while (DateTime.UtcNow <= deadline)
            {
                if (client.AreResultsAvailable())
                    return status;
                Thread.Sleep(poll);
            }
            throw new TimeoutException($"OpenSTAAD reported no available analysis results for '{Path.GetFileName(stdPath)}' before timeout.");
        }
        finally
        {
            client.SetSilentMode(false);
        }
    }

    private static double[] Copy6(object? boxed)
    {
        if (boxed is double[] arr && arr.Length >= 6)
            return arr[..6];
        if (boxed is Array gen && gen.Length >= 6)
        {
            var res = new double[6];
            for (int i = 0; i < 6; i++) res[i] = Convert.ToDouble(gen.GetValue(i));
            return res;
        }
        throw new InvalidOperationException("OpenSTAAD COM call did not return a 6-element numeric array.");
    }
}

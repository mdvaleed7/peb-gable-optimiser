using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Text;
using System.Windows;
using System.Windows.Controls;
using System.Windows.Media;
using System.Windows.Shapes;
using Microsoft.Win32;
using PebOptimiser.Core.Model;
using PebOptimiser.Core.Optimisation;
using PebOptimiser.Core.Staad;
using Wpf.Ui.Appearance;
using Wpf.Ui.Controls;
using IoPath = System.IO.Path;
using TextBlock = System.Windows.Controls.TextBlock;

namespace PebOptimiser.Ui;

public partial class MainWindow : FluentWindow
{
    private PebOptimiserInput _currentInput;
    private PebDesign _activeDesign;
    private PebEvaluationResult? _latestEval;
    private bool _isBusy;
    private string? _evaluatedUiSnapshot;

    public MainWindow()
    {
        InitializeComponent();
        _currentInput = PebOptimiserInput.CreateSingleSpanPortal(20.0, 40.0, 7.0, 0.10);
        _activeDesign = _currentInput.Seed.Clone();
        Loaded += (_, _) => RunCheckSync();
    }

    private void ThemeToggle_Changed(object sender, RoutedEventArgs e)
    {
        if (!IsLoaded) return;
        ApplicationThemeManager.Apply(ThemeToggle.IsChecked == true ? ApplicationTheme.Dark : ApplicationTheme.Light);
    }

    private void Preset_SelectionChanged(object sender, SelectionChangedEventArgs e)
    {
        if (!IsLoaded) return;
        if (CmbPreset.SelectedIndex == 0)
        {
            _currentInput = PebOptimiserInput.CreateSingleSpanPortal(20.0, 40.0, 7.0, 0.10);
            TxtSpans.Text = "20";
            TxtEave.Text = "7.0";
            TxtSlope.Text = "0.10";
            TxtBay.Text = "7.5";
            TxtFy.Text = "345";
            TxtFu.Text = "490";
            TxtVb.Text = "44";
            TxtLl.Text = "0.75";
            TxtSdl.Text = "0.15";
            TxtColl.Text = "0.10";
        }
        else
        {
            _currentInput = PebOptimiserInput.CreateDefaultTwoSpanDemo();
            TxtSpans.Text = string.Join(", ", _currentInput.Spans.Select(s => s.ToString("0.##", CultureInfo.InvariantCulture)));
            TxtEave.Text = _currentInput.EaveHeight.ToString("0.##", CultureInfo.InvariantCulture);
            TxtSlope.Text = _currentInput.Slope.ToString("0.###", CultureInfo.InvariantCulture);
            TxtBay.Text = _currentInput.Bay.ToString("0.##", CultureInfo.InvariantCulture);
            TxtFy.Text = _currentInput.FyMpa.ToString("0", CultureInfo.InvariantCulture);
            TxtFu.Text = _currentInput.FuMpa.ToString("0", CultureInfo.InvariantCulture);
            TxtVb.Text = _currentInput.Wind.Vb.ToString("0.#", CultureInfo.InvariantCulture);
            TxtLl.Text = _currentInput.QLlPlan.ToString("0.##", CultureInfo.InvariantCulture);
            TxtSdl.Text = _currentInput.QSdlSlope.ToString("0.##", CultureInfo.InvariantCulture);
            TxtColl.Text = _currentInput.QCollPlan.ToString("0.##", CultureInfo.InvariantCulture);
        }
        _activeDesign = _currentInput.Seed.Clone();
        RunCheckSync();
    }

    private PebOptimiserInput BuildInputFromUi()
    {
        static double ParseD(string text, string label)
        {
            if (!double.TryParse(text.Trim(), NumberStyles.Float, CultureInfo.InvariantCulture, out double v) || !double.IsFinite(v))
                throw new ArgumentException($"Invalid numeric value for {label}: '{text}'.");
            return v;
        }

        double[] spans = TxtSpans.Text
            .Split(',', StringSplitOptions.RemoveEmptyEntries | StringSplitOptions.TrimEntries)
            .Select(s => ParseD(s, "Span"))
            .ToArray();
        if (spans.Length == 0 || spans.Any(s => s <= 0))
            throw new ArgumentException("Spans must contain one or more positive lengths (e.g. '20' or '24, 24').");

        double eave = ParseD(TxtEave.Text, "Eave Height");
        double slope = ParseD(TxtSlope.Text, "Slope");
        double bay = ParseD(TxtBay.Text, "Bay Spacing");

        if (spans.Length != 1)
            throw new ArgumentException("The UI does not collect reviewed multi-span wind coefficients. Multi-span sizing is blocked; the old two-span preset is demonstration data only.");
        PebOptimiserInput inp = PebOptimiserInput.CreateSingleSpanPortal(spans[0], Math.Max(spans[0] * 2.0, bay * 4.0), eave, slope);

        inp.Spans = spans;
        inp.EaveHeight = eave;
        inp.Slope = slope;
        inp.Bay = bay;
        inp.DesignCode = CmbCode.SelectedIndex == 1 ? "2026" : "2007";
        inp.BaseExt = CmbBaseExt.SelectedIndex == 1 ? "FIXED" : "PINNED";
        inp.FyMpa = ParseD(TxtFy.Text, "fy");
        inp.FuMpa = ParseD(TxtFu.Text, "fu");
        inp.PurlinSpacing = ParseD(TxtPurlin.Text, "Purlin Spacing");
        inp.FlyEvery = Math.Max(1, int.Parse(TxtFly.Text.Trim(), CultureInfo.InvariantCulture));
        inp.Wind.Vb = ParseD(TxtVb.Text, "Wind Vb");
        inp.QLlPlan = ParseD(TxtLl.Text, "Live Load");
        inp.QSdlSlope = ParseD(TxtSdl.Text, "SDL");
        inp.QCollPlan = ParseD(TxtColl.Text, "Collateral");
        inp.Limits.DcTarget = ParseD(TxtDcTarget.Text, "D/C Target");
        inp.Options.Stiffeners = SwStiffeners.IsChecked == true;
        inp.Options.ScreenCombos = SwScreen.IsChecked == true;
        inp.Validate();
        return inp;
    }

    private string UiSnapshot() => string.Join("|", TxtSpans.Text, TxtEave.Text, TxtSlope.Text,
        TxtBay.Text, CmbCode.SelectedIndex, CmbBaseExt.SelectedIndex, TxtFy.Text, TxtFu.Text,
        TxtPurlin.Text, TxtFly.Text, TxtVb.Text, TxtLl.Text, TxtSdl.Text, TxtColl.Text, TxtDcTarget.Text,
        SwStiffeners.IsChecked, SwScreen.IsChecked);

    private bool HasCurrentModel()
    {
        if (_latestEval?.Model is not null && _evaluatedUiSnapshot == UiSnapshot()) return true;
        StatusBanner.Severity = InfoBarSeverity.Warning;
        StatusBanner.Title = "No Current Evaluated Model";
        StatusBanner.Message = "Run Check Seed or Optimise again before exporting or screening STAAD.Pro output.";
        return false;
    }

    private void SetBusy(bool busy, string message)
    {
        _isBusy = busy;
        BusyRing.Visibility = busy ? Visibility.Visible : Visibility.Collapsed;
        BtnCheckSeed.IsEnabled = !busy;
        BtnOptimise.IsEnabled = !busy;
        BtnExportStd.IsEnabled = !busy;
        BtnStaadVerify.IsEnabled = !busy;
        TxtFooter.Text = message;
    }

    private void AppendLog(string line)
    {
        Dispatcher.Invoke(() =>
        {
            TxtLog.AppendText(line + Environment.NewLine);
            TxtLog.ScrollToEnd();
        });
    }

    private void CheckSeed_Click(object sender, RoutedEventArgs e) => RunCheckSync();

    private void RunCheckSync()
    {
        if (_isBusy) return;
        _evaluatedUiSnapshot = null;
        try
        {
            _currentInput = BuildInputFromUi();
            _activeDesign = _currentInput.Seed.Clone();
            var sw = Stopwatch.StartNew();
            _latestEval = PebEvaluator.Evaluate(_currentInput, _activeDesign, computeBuckling: true);
            sw.Stop();
            _evaluatedUiSnapshot = UiSnapshot();

            TxtLog.Clear();
            AppendLog($"=== SEED CHECK: {_currentInput.Name} (IS 800:{_currentInput.DesignCode}) ===");
            AppendLog($"Result: ok={_latestEval.Ok} | Weight={_latestEval.WeightKg:F2} kg | Max D/C={_latestEval.MaxRatio:F4} | lambda_cr={_latestEval.LamCrGravity:F3} | {sw.Elapsed.TotalMilliseconds:F1} ms");
            UpdateDisplay(_latestEval, sw.Elapsed.TotalSeconds, "Seed Check");
        }
        catch (Exception ex)
        {
            StatusBanner.Severity = InfoBarSeverity.Error;
            StatusBanner.Title = "Input / Evaluation Error";
            StatusBanner.Message = ex.Message;
        }
    }

    private async void Optimise_Click(object sender, RoutedEventArgs e)
    {
        if (_isBusy) return;
        _evaluatedUiSnapshot = null;
        string snapshot = UiSnapshot();
        PebOptimiserInput inp;
        int shakePasses;
        try
        {
            inp = BuildInputFromUi();
            shakePasses = Math.Clamp(int.Parse(TxtShake.Text.Trim(), CultureInfo.InvariantCulture), 0, 5);
        }
        catch (Exception ex)
        {
            StatusBanner.Severity = InfoBarSeverity.Error;
            StatusBanner.Title = "Invalid Input";
            StatusBanner.Message = ex.Message;
            return;
        }

        _currentInput = inp;
        TxtLog.Clear();
        SetBusy(true, $"Optimising {inp.Name} on {Environment.ProcessorCount} threads...");
        StatusBanner.Severity = InfoBarSeverity.Informational;
        StatusBanner.Title = "Multi-Core C# Optimisation Running...";
        StatusBanner.Message = $"Spans=[{string.Join(", ", inp.Spans)}] m | IS 800:{inp.DesignCode} | Stiffeners={inp.Options.Stiffeners}";

        try
        {
            var opt = await Task.Run(() => PebSearchOptimiser.Optimise(inp, log: AppendLog, shakePasses: shakePasses));
            _activeDesign = opt.Design;
            _latestEval = opt.Evaluation;
            _evaluatedUiSnapshot = snapshot;
            AppendLog($"OPTIMISED: ok={opt.Evaluation.Ok} | Weight={opt.Evaluation.WeightKg:F2} kg | Max D/C={opt.Evaluation.MaxRatio:F4} | Evals={opt.FullEvaluations}+{opt.ScreenedEvaluations} | Time={opt.ElapsedSeconds:F2} s");
            UpdateDisplay(opt.Evaluation, opt.ElapsedSeconds, $"Optimised ({opt.FullEvaluations + opt.ScreenedEvaluations} evals)");
        }
        catch (Exception ex)
        {
            StatusBanner.Severity = InfoBarSeverity.Error;
            StatusBanner.Title = "Optimisation Failed";
            StatusBanner.Message = ex.Message;
            AppendLog("ERROR: " + ex.Message);
        }
        finally
        {
            SetBusy(false, "Ready | Native C# (.NET 10) PebOptimiser Engine");
        }
    }

    private void ExportStd_Click(object sender, RoutedEventArgs e)
    {
        if (_isBusy || !HasCurrentModel()) return;

        var dlg = new OpenFolderDialog { Title = "Select Output Folder for STAAD.Pro .std Suite" };
        if (dlg.ShowDialog(this) != true) return;

        try
        {
            var paths = StdExporter.ExportDesignSuite(
                _latestEval!.Model!, IoPath.Combine(dlg.FolderName, $"peb_{Guid.NewGuid():N}"), _currentInput.FlyEvery, _currentInput.Limits.DcTarget,
                _currentInput.Limits.RafterDefl, _currentInput.Limits.EaveDrift,
                _latestEval.WeldedLx, _latestEval.StiffenerLayout, includeForcePrints: true);

            AppendLog($"Exported STAAD.Pro suite to {IoPath.GetDirectoryName(paths.UlsPath)}:");
            AppendLog($"  ULS      : {paths.UlsPath}");
            if (paths.Mth1Path is not null) AppendLog($"  ULS MTH1 : {paths.Mth1Path}");
            AppendLog($"  SLS      : {paths.SlsPath}");
            AppendLog($"  BUCKLING : {paths.BucklingPath}");

            StatusBanner.Severity = InfoBarSeverity.Success;
            StatusBanner.Title = "STAAD.Pro .std Suite Exported";
            StatusBanner.Message = $"Saved ULS, SLS, and Buckling .std models to {IoPath.GetDirectoryName(paths.UlsPath)}";
        }
        catch (Exception ex)
        {
            StatusBanner.Severity = InfoBarSeverity.Error;
            StatusBanner.Title = "Export Error";
            StatusBanner.Message = ex.Message;
        }
    }

    private async void StaadVerify_Click(object sender, RoutedEventArgs e)
    {
        if (_isBusy || !HasCurrentModel()) return;
        var dlg = new OpenFolderDialog { Title = "Select Working Folder for Headless STAAD.Pro Verification" };
        if (dlg.ShowDialog(this) != true) return;

        SetBusy(true, "Running headless STAAD.Pro verification (SProStaad.exe)...");
        try
        {
            var paths = StdExporter.ExportDesignSuite(
                _latestEval!.Model!, IoPath.Combine(dlg.FolderName, $"peb_{Guid.NewGuid():N}"), _currentInput.FlyEvery, _currentInput.Limits.DcTarget,
                _currentInput.Limits.RafterDefl, _currentInput.Limits.EaveDrift,
                _latestEval.WeldedLx, _latestEval.StiffenerLayout, includeForcePrints: true);

            var (ulsRun, slsRun) = await Task.Run(() =>
            {
                var u = HeadlessStaadRunner.RunStd(paths.UlsPath);
                var s = HeadlessStaadRunner.RunStd(paths.SlsPath);
                return (u, s);
            });

            AppendLog($"STAAD ULS completed in {ulsRun.Elapsed.TotalSeconds:F1} s: {ulsRun.MemberEndForces.Count} force pairs, {ulsRun.CodeChecks.Count} code checks.");
            AppendLog($"STAAD SLS completed in {slsRun.Elapsed.TotalSeconds:F1} s: {slsRun.JointDisplacements.Count} joint displacements.");
            var evidence = StaadScreening.Assess(_latestEval!.Model!, paths, ulsRun, slsRun, _currentInput.Limits.DcTarget);
            StatusBanner.Severity = evidence.HasFailure ? InfoBarSeverity.Error : InfoBarSeverity.Warning;
            StatusBanner.Title = evidence.Title;
            StatusBanner.Message = evidence.Detail;
            AppendLog($"{evidence.Title}: {evidence.Detail}");
        }
        catch (Exception ex)
        {
            StatusBanner.Severity = InfoBarSeverity.Error;
            StatusBanner.Title = "STAAD.Pro Verification Error";
            StatusBanner.Message = ex.Message;
            AppendLog("STAAD VERIFY ERROR: " + ex.Message);
        }
        finally
        {
            SetBusy(false, "Ready | Native C# (.NET 10) PebOptimiser Engine");
        }
    }

    private void ExportCsv_Click(object sender, RoutedEventArgs e)
    {
        if (_latestEval is null || _latestEval.Rows.Count == 0) return;
        var dlg = new SaveFileDialog
        {
            Filter = "CSV files (*.csv)|*.csv",
            FileName = $"{_currentInput.Name}_Checks.csv"
        };
        if (dlg.ShowDialog(this) != true) return;

        var sb = new StringBuilder();
        sb.AppendLine("Line,MemberId,Station,DepthMm,Check,Ratio,Limit,LoadCase,N_kN,V_kN,M_kNm");
        foreach (var r in _latestEval.Rows.OrderByDescending(x => x.Ratio))
            sb.AppendLine(FormattableString.Invariant($"{r.Line},{r.MemberId},{r.StationJ:F3},{r.DepthMm},{r.Check},{r.Ratio:F4},{r.Limit:F3},{r.LoadCase},{r.N:F2},{r.V:F2},{r.M:F2}"));
        File.WriteAllText(dlg.FileName, sb.ToString(), new UTF8Encoding(false));

        StatusBanner.Severity = InfoBarSeverity.Success;
        StatusBanner.Title = "Exported Checks CSV";
        StatusBanner.Message = dlg.FileName;
    }

    private void UpdateDisplay(PebEvaluationResult eval, double elapsedSec, string modeLabel)
    {
        var gov = eval.Rows.OrderByDescending(r => r.Ratio).FirstOrDefault();
        KpiWeight.Text = $"{eval.WeightKg:F1} kg";
        KpiMaxDc.Text = $"{eval.MaxRatio:F4}";
        KpiGov.Text = gov is not null ? $"{gov.Line} · {gov.Check}" : "—";
        KpiLamCr.Text = double.IsFinite(eval.LamCrGravity) ? $"{eval.LamCrGravity:F2}" : "—";
        KpiStatus.Text = $"{(eval.Ok ? "SCREEN OK" : "SCREEN FAILED")} ({elapsedSec:F2} s)";

        ChecksGrid.ItemsSource = eval.Rows.OrderByDescending(r => r.Ratio).ToList();

        StatusBanner.Severity = InfoBarSeverity.Warning;
        StatusBanner.Title = $"{modeLabel}: {(eval.Ok ? "INTERNAL SCREEN ONLY" : "SCREEN FAILED / NOT ASSESSED")}";
        StatusBanner.Message = eval.Error ??
            $"Weight = {eval.WeightKg:F1} kg | Max D/C = {eval.MaxRatio:F4} ({gov?.Line} {gov?.Check}) | λ_cr = {KpiLamCr.Text}. Independent project verification required.";

        RenderFrameDiagram();
    }

    private void FrameCanvas_SizeChanged(object sender, SizeChangedEventArgs e) => RenderFrameDiagram();

    private void RenderFrameDiagram()
    {
        FrameCanvas.Children.Clear();
        if (_latestEval?.Model is null) return;

        double cw = FrameCanvas.ActualWidth;
        double ch = FrameCanvas.ActualHeight;
        if (cw < 200 || ch < 160) return;

        var mdl = _latestEval.Model;
        if (mdl.Nodes.Count == 0) return;

        double minX = mdl.Nodes.Values.Min(n => n.X);
        double maxX = mdl.Nodes.Values.Max(n => n.X);
        double minY = mdl.Nodes.Values.Min(n => n.Y);
        double maxY = mdl.Nodes.Values.Max(n => n.Y);
        double spanW = Math.Max(maxX - minX, 1.0);
        double spanH = Math.Max(maxY - minY, 1.0);

        double padX = 64, padY = 56;
        double scale = Math.Min((cw - 2 * padX) / spanW, (ch - 2 * padY) / spanH);
        double offX = (cw - spanW * scale) * 0.5 - minX * scale;
        double offY = ch - padY + minY * scale;

        Point Map(double x, double y) => new(offX + x * scale, offY - y * scale);

        // Max D/C ratio per member ID from real evaluation rows
        var dcByMember = _latestEval.Rows
            .GroupBy(r => r.MemberId)
            .ToDictionary(g => g.Key, g => g.Max(r => r.Ratio));

        // Draw members as true tapered polygons color-coded by D/C ratio
        foreach (var m in mdl.Members)
        {
            var (x1, y1) = mdl.Nodes[m.NodeA];
            var (x2, y2) = mdl.Nodes[m.NodeB];
            Point p1 = Map(x1, y1);
            Point p2 = Map(x2, y2);

            double dc = dcByMember.GetValueOrDefault(m.Id, 0.0);
            Color c = dc > 1.0 ? Color.FromRgb(220, 38, 38)
                : dc > 0.85 ? Color.FromRgb(217, 119, 6)
                : Color.FromRgb(22, 163, 74);

            // Visual tapered thickness proportional to actual depth Da/Db (exaggerated gently for readability)
            double dx = p2.X - p1.X, dy = p2.Y - p1.Y;
            double len = Math.Max(Math.Sqrt(dx * dx + dy * dy), 1e-6);
            double nx = -dy / len, ny = dx / len;
            double h1 = Math.Clamp(m.Da * scale * 0.65, 3.0, 14.0);
            double h2 = Math.Clamp(m.Db * scale * 0.65, 3.0, 14.0);

            var poly = new Polygon
            {
                Fill = new SolidColorBrush(Color.FromArgb(175, c.R, c.G, c.B)),
                Stroke = new SolidColorBrush(c),
                StrokeThickness = 1.4,
                Points = new PointCollection
                {
                    new Point(p1.X + nx * h1, p1.Y + ny * h1),
                    new Point(p2.X + nx * h2, p2.Y + ny * h2),
                    new Point(p2.X - nx * h2, p2.Y - ny * h2),
                    new Point(p1.X - nx * h1, p1.Y - ny * h1),
                },
                ToolTip = $"Member {m.Id} | Da={m.Da * 1000:F0} mm, Db={m.Db * 1000:F0} mm | Max D/C={dc:F3}"
            };
            FrameCanvas.Children.Add(poly);
        }

        // Draw supports (triangles for pinned, rectangles for fixed)
        foreach (var (nid, kind) in mdl.Supports)
        {
            var (sx, sy) = mdl.Nodes[nid];
            Point sp = Map(sx, sy);
            if (kind.Equals("FIXED", StringComparison.OrdinalIgnoreCase))
            {
                var rect = new Rectangle { Width = 18, Height = 8, Fill = Brushes.DimGray, Stroke = Brushes.Black, StrokeThickness = 1.2 };
                Canvas.SetLeft(rect, sp.X - 9);
                Canvas.SetTop(rect, sp.Y);
                FrameCanvas.Children.Add(rect);
            }
            else
            {
                var tri = new Polygon
                {
                    Fill = Brushes.SlateGray,
                    Stroke = Brushes.Black,
                    StrokeThickness = 1.2,
                    Points = new PointCollection { sp, new Point(sp.X - 9, sp.Y + 13), new Point(sp.X + 9, sp.Y + 13) }
                };
                FrameCanvas.Children.Add(tri);
            }
        }

        // Title & span annotations
        var hdr = new TextBlock
        {
            Text = $"{_currentInput.Name} — Spans: [{string.Join(" + ", _currentInput.Spans.Select(s => $"{s:0.#} m"))}] | Eave: {_currentInput.EaveHeight:0.#} m | Slope: 1:{1.0 / Math.Max(_currentInput.Slope, 1e-6):0.#} | Weight: {_latestEval.WeightKg:F1} kg",
            FontSize = 12,
            FontWeight = FontWeights.SemiBold,
            Foreground = Brushes.DarkSlateGray
        };
        Canvas.SetLeft(hdr, 14);
        Canvas.SetTop(hdr, 10);
        FrameCanvas.Children.Add(hdr);
    }
}

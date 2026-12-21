namespace PebOptimiser.Core.Model;

public sealed record GableCpeCase(string Label, double[] Walls, double[] Roof);

/// <summary>
/// IS 875 (Part 3):2015 Table 5 (walls), Table 6 (duopitch roof), and Cl. 6.3 / 7.2 design wind pressure.
/// Exact port of is875_cpe.py and peb_frame_model.design_wind_pressure().
/// </summary>
public static class Is875WindCpe
{
    private readonly record struct Table5Row(
        double HwMax, double LwMin, double LwMax,
        (double A, double B, double C, double D) Deg0,
        (double A, double B, double C, double D) Deg90);

    private static readonly Table5Row[] Table5 =
    {
        new(0.5, 1.0, 1.5, (0.7, -0.20, -0.5, -0.5), (-0.5, -0.5, 0.7, -0.20)),
        new(0.5, 1.5, 4.0, (0.7, -0.25, -0.6, -0.6), (-0.5, -0.5, 0.7, -0.10)),
        new(1.5, 1.0, 1.5, (0.7, -0.25, -0.6, -0.6), (-0.6, -0.6, 0.7, -0.25)),
        new(1.5, 1.5, 4.0, (0.7, -0.30, -0.7, -0.7), (-0.5, -0.5, 0.7, -0.10)),
        new(6.0, 1.0, 1.5, (0.8, -0.25, -0.8, -0.8), (-0.8, -0.8, 0.8, -0.25)),
        new(6.0, 1.5, 4.0, (0.7, -0.40, -0.7, -0.7), (-0.5, -0.5, 0.8, -0.10)),
    };

    private static readonly (double[] Angles, double[] Ef, double[] Gh, double[] Eg) BandLe05 =
    (
        new[] { 0.0, 5.0, 10.0, 20.0, 30.0, 45.0, 60.0 },
        new[] { -0.8, -0.9, -1.2, -0.4, 0.0, 0.3, 0.7 },
        new[] { -0.4, -0.4, -0.4, -0.4, -0.4, -0.5, -0.6 },
        new[] { -0.8, -0.8, -0.8, -0.7, -0.7, -0.7, -0.7 }
    );

    private static readonly (double[] Angles, double[] Ef, double[] Gh, double[] Eg) Band05To15 =
    (
        new[] { 0.0, 5.0, 10.0, 20.0, 30.0, 45.0, 60.0 },
        new[] { -0.8, -0.9, -1.1, -0.7, -0.2, 0.2, 0.6 },
        new[] { -0.6, -0.6, -0.6, -0.5, -0.5, -0.5, -0.5 },
        new[] { -1.0, -0.9, -0.8, -0.8, -0.8, -0.8, -0.8 }
    );

    private static readonly (double[] Angles, double[] Ef, double[] Gh, double[] Eg) Band15To60 =
    (
        new[] { 0.0, 5.0, 10.0, 20.0, 30.0, 40.0, 50.0, 60.0 },
        new[] { -0.7, -0.7, -0.7, -0.8, -1.0, -0.2, 0.2, 0.5 },
        new[] { -0.6, -0.6, -0.6, -0.6, -0.5, -0.5, -0.5, -0.5 },
        new[] { -0.9, -0.8, -0.8, -0.8, -0.8, -0.8, -0.8, -0.8 }
    );

    /// <summary>
    /// IS 875 (Part 3):2015 Cl. 6.3 &amp; 7.2: Vz = Vb*k1*k2*k3*k4, pz = 0.6*Vz^2 / 1000 (kN/m^2),
    /// pd = max(Kd*Ka*Kc*pz, 0.7*pz).
    /// </summary>
    public static (double Pd, double Pz, double Vz) DesignWindPressure(
        double vb, double k1, double k2, double k3, double k4, double kd, double ka, double kc)
    {
        double vz = vb * k1 * k2 * k3 * k4;
        double pz = 0.6 * vz * vz / 1000.0;
        double pd = Math.Max(kd * ka * kc * pz, 0.7 * pz);
        return (pd, pz, vz);
    }

    public static List<GableCpeCase> SingleSpanGableCpe(double spanM, double lengthM, double eaveHeightM, double slope)
    {
        if (spanM <= 0 || lengthM <= 0 || eaveHeightM <= 0 || slope < 0)
            throw new ArgumentException("spanM, lengthM, eaveHeightM must be positive and slope >= 0.");

        double w = Math.Min(spanM, lengthM);
        double lDim = Math.Max(spanM, lengthM);
        double hw = eaveHeightM / w;
        double lw = Math.Min(lDim / w, 4.0);
        if (hw >= 6.0)
            throw new ArgumentException($"IS 875-3 Table 6 requires h/w < 6 (got h/w = {hw:F2}).");
        double angleDeg = Math.Atan(slope) * (180.0 / Math.PI);
        if (angleDeg > 60.0)
            throw new ArgumentException($"IS 875-3 Table 6 applies up to 60 deg roof angle (got {angleDeg:F1} deg).");

        (double A, double B, double C, double D)? wallNorm = null;
        (double A, double B, double C, double D)? wallLong = null;
        foreach (var row in Table5)
        {
            bool hwOk = row.HwMax < 6.0 ? hw <= row.HwMax : hw < 6.0;
            if (hwOk && lw >= row.LwMin && lw <= row.LwMax)
            {
                (wallNorm, wallLong) = lengthM >= spanM ? (row.Deg0, row.Deg90) : (row.Deg90, row.Deg0);
                break;
            }
        }
        if (wallNorm is null || wallLong is null)
            throw new InvalidOperationException($"No Table 5 band matched h/w={hw:F3}, l/w={lw:F3}.");

        var wn = wallNorm.Value;
        var wl = wallLong.Value;
        double wWindward = lengthM >= spanM ? wn.A : wn.C;
        double wLeeward = lengthM >= spanM ? wn.B : wn.D;
        double wSideL = lengthM >= spanM ? wl.A : wl.C;
        double wSideR = lengthM >= spanM ? wl.B : wl.D;

        var band = hw <= 0.5 ? BandLe05 : hw <= 1.5 ? Band05To15 : Band15To60;
        double ef = Math.Round(Interp(band.Angles, band.Ef, angleDeg), 3);
        double gh = Math.Round(Interp(band.Angles, band.Gh, angleDeg), 3);
        double eg = Math.Round(Interp(band.Angles, band.Eg, angleDeg), 3);

        return new List<GableCpeCase>
        {
            new("+X", new[] { wWindward, wLeeward }, new[] { ef, gh }),
            new("-X", new[] { wLeeward, wWindward }, new[] { gh, ef }),
            new("LONG", new[] { wSideL, wSideR }, new[] { eg, eg }),
        };
    }

    private static double Interp(double[] xs, double[] ys, double x)
    {
        if (x <= xs[0]) return ys[0];
        if (x >= xs[^1]) return ys[^1];
        for (int i = 0; i < xs.Length - 1; i++)
        {
            if (x >= xs[i] && x <= xs[i + 1])
            {
                double t = (x - xs[i]) / (xs[i + 1] - xs[i]);
                return ys[i] + t * (ys[i + 1] - ys[i]);
            }
        }
        return ys[^1];
    }
}

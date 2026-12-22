using PebOptimiser.Core.Model;

namespace PebOptimiser.Core.Solver;

/// <summary>Small-displacement, centroidal Euler–Bernoulli linearly tapered member.
/// Integrates axial/bending flexibility in actual member start-to-end coordinates;
/// no tapered shear, offsets, torsion or local instability are implied.</summary>
internal sealed class TaperedElasticMember
{
    private static readonly double[] Points = { -0.9602898564975363, -0.7966664774136267, -0.5255324099163290, -0.1834346424956498, 0.1834346424956498, 0.5255324099163290, 0.7966664774136267, 0.9602898564975363 };
    private static readonly double[] Weights = { 0.1012285362903763, 0.2223810344533745, 0.3137066458778873, 0.3626837833783620, 0.3626837833783620, 0.3137066458778873, 0.2223810344533745, 0.1012285362903763 };

    public double[,] Stiffness { get; } = new double[6, 6];
    private readonly double[][] _force = { new double[6], new double[6], new double[6], new double[6] };

    public TaperedElasticMember(double length, double depthStart, double depthEnd, Plates plates)
    {
        double ea = 0, f11 = 0, f12 = 0, f22 = 0;
        var ax = new double[2];
        var thetaL = new double[2];
        var thetaR = new double[2];
        double halfL = length / 2;
        // Subdivide very deep taper ratios so no quadrature assumes constant web/flange properties.
        int intervals = Math.Max(1, (int)Math.Ceiling(Math.Abs(Math.Log(depthEnd / depthStart)) / Math.Log(2)));
        for (int j = 0; j < intervals; j++)
        {
            for (int i = 0; i < Points.Length; i++)
            {
                double r = (j + (1 + Points[i]) / 2) / intervals;
                double h = 1 - r;
                double dx = halfL * Weights[i] / intervals;
                var pr = Is800Engine.ComputeISection(depthStart + r * (depthEnd - depthStart), plates);
                double dax = dx / (SteelConstants.ESteel * pr.A);
                double db = dx / (SteelConstants.ESteel * pr.Iz);
                ea += dax;
                f11 += db * h * h;
                f12 -= db * h * r;
                f22 += db * r * r;
                // Unit triangular distributed loads at start / end.
                ax[0] += dax * halfL * h * h;
                ax[1] += dax * halfL * (1 - r * r);
                double x = r * length;
                double mL = -length * x / 3 + x * x * (0.5 - r / 6);
                double mR = -length * x / 6 + x * x * r / 6;
                thetaL[0] -= db * h * mL; thetaR[0] += db * r * mL;
                thetaL[1] -= db * h * mR; thetaR[1] += db * r * mR;
            }
        }
        double det = f11 * f22 - f12 * f12;
        if (!(ea > 0) || !(det > 0) || !double.IsFinite(ea) || !double.IsFinite(det))
            throw new InvalidOperationException("Invalid tapered member flexibility.");
        double k11 = f22 / det, k12 = -f12 / det, k22 = f11 / det;
        double[] b1 = { 0, 1 / length, 1, 0, -1 / length, 0 };
        double[] b2 = { 0, 1 / length, 0, 0, -1 / length, 1 };
        double axial = 1 / ea;
        Stiffness[0, 0] = Stiffness[3, 3] = axial;
        Stiffness[0, 3] = Stiffness[3, 0] = -axial;
        for (int i = 0; i < 6; i++)
            for (int j = 0; j < 6; j++)
                Stiffness[i, j] += b1[i] * (k11 * b1[j] + k12 * b2[j]) + b2[i] * (k12 * b1[j] + k22 * b2[j]);

        for (int i = 0; i < 2; i++)
        {
            double right = ax[i] / ea;
            _force[i][0] = right - halfL;
            _force[i][3] = -right;
            _force[i + 2][1] = -length * (i == 0 ? 2 : 1) / 6;
            _force[i + 2][4] = -length * (i == 0 ? 1 : 2) / 6;
            double q1 = k11 * thetaL[i] + k12 * thetaR[i];
            double q2 = k12 * thetaL[i] + k22 * thetaR[i];
            for (int a = 0; a < 6; a++)
                _force[i + 2][a] -= b1[a] * q1 + b2[a] * q2;
        }
    }

    public double[] FixedEndForces(double qxStart, double qxEnd, double qyStart, double qyEnd)
    {
        var f = new double[6];
        for (int a = 0; a < f.Length; a++)
            f[a] = qxStart * _force[0][a] + qxEnd * _force[1][a] + qyStart * _force[2][a] + qyEnd * _force[3][a];
        return f;
    }
}

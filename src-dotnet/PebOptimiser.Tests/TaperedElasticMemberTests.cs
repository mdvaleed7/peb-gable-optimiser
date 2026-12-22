using PebOptimiser.Core;
using PebOptimiser.Core.Solver;
using Xunit;

namespace PebOptimiser.Tests;

public class TaperedElasticMemberTests
{
    [Theory]
    [InlineData(.60, .60, -4.3933871388, -1.9770242124, .0220588235)]
    [InlineData(.60, .30, -6.2751839865, -2.6024192983, .0249215792)]
    [InlineData(.30, .60, -13.7096051991, -6.6375538827, .0249215792)]
    public void CantileverMatchesIndependentVariableSectionIntegrals(double root, double tip,
        double expectedTipMm, double expectedUdlMm, double expectedAxialMm)
    {
        var e = new TaperedElasticMember(6, root, tip, new Plates(.01, .2, .02, .2, .02));
        var k = e.Stiffness;
        var fixedUniform = e.FixedEndForces(0, 0, -2, -2);
        double SolveV(double fy, double mz) => 1000 * (k[5,5] * fy - k[4,5] * mz) /
            (k[4,4] * k[5,5] - k[4,5] * k[5,4]);

        // Independent integrals for m(x)=L-x with linear depth and the specified I-section:
        // v_tip(P)=P∫m²/EI; v_tip(w)=w∫m³/(2EI); u_tip(P)=P∫1/EA.
        Assert.InRange(Math.Abs(SolveV(-10, 0) - expectedTipMm), 0, 0.00002);
        Assert.InRange(Math.Abs(SolveV(-fixedUniform[4], -fixedUniform[5]) - expectedUdlMm), 0, 0.00002);
        Assert.InRange(Math.Abs(10 * 1000 / k[3,3] - expectedAxialMm), 0, 0.00002);
        Assert.Equal(12, fixedUniform[1] + fixedUniform[4], 10);
        Assert.Equal(36, fixedUniform[2] + fixedUniform[5] + 6 * fixedUniform[4], 10);
    }

    [Fact]
    public void TriangularLoadConservesFixedEndForceAndMoment()
    {
        var e = new TaperedElasticMember(6, .6, .3, new Plates(.01, .2, .02, .2, .02));
        var f = e.FixedEndForces(-1, -3, -2, -4);
        Assert.Equal(12, f[0] + f[3], 10);
        Assert.Equal(18, f[1] + f[4], 10);
        Assert.Equal(60, f[2] + f[5] + 6 * f[4], 10);
    }
}

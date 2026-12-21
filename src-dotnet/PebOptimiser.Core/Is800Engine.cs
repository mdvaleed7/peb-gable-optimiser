namespace PebOptimiser.Core;

public readonly record struct Plates(double Tw, double BfIn, double TfIn, double BfOut, double TfOut)
{
    public Plates(double tw, double bf, double tf) : this(tw, bf, tf, bf, tf) { }
    public bool IsSymmetric => Math.Abs(BfIn - BfOut) < 1e-12 && Math.Abs(TfIn - TfOut) < 1e-12;
}

public readonly record struct SectionProps(
    double A, double Iz, double Iy, double Zp, double ZeIn, double ZeOut, double J, double Iw);

/// <summary>
/// Exact welded I-section properties and IS 800:2007 / IS 800:2026 station checks (SI: m, kN, kNm, MPa).
/// Matches is800.py and is800_2026.py bit-for-bit to double precision.
/// </summary>
public static class Is800Engine
{
    public const double ESteel = 200e6;   // kN/m^2 (200 GPa)
    public const double Poisson = 0.30;
    public const double GSteel = ESteel / (2.0 * (1.0 + Poisson));
    public const double Gm0 = 1.10;
    public const double Gm1 = 1.25;
    public const double AlphaA = 0.21;
    public const double AlphaB = 0.34;
    public const double AlphaC = 0.49;
    public const double AlphaD = 0.76;
    public const double AlphaLt = 0.49;   // Cl. 8.2.2 welded sections

    public static SectionProps ComputeISection(double D, Plates p)
    {
        double d = D - p.TfIn - p.TfOut;
        if (d <= 0) throw new ArgumentOutOfRangeException(nameof(D), "Web clear depth must be positive.");
        double aIn = p.BfIn * p.TfIn;
        double aOut = p.BfOut * p.TfOut;
        double aWeb = d * p.Tw;
        double A = aIn + aOut + aWeb;

        double yIn = p.TfIn / 2.0;
        double yWeb = p.TfIn + d / 2.0;
        double yOut = D - p.TfOut / 2.0;
        double yBar = (aIn * yIn + aWeb * yWeb + aOut * yOut) / A;

        double iz = aIn * (p.TfIn * p.TfIn / 12.0 + (yIn - yBar) * (yIn - yBar))
                  + aWeb * (d * d / 12.0 + (yWeb - yBar) * (yWeb - yBar))
                  + aOut * (p.TfOut * p.TfOut / 12.0 + (yOut - yBar) * (yOut - yBar));
        double iy = (p.TfIn * p.BfIn * p.BfIn * p.BfIn
                   + p.TfOut * p.BfOut * p.BfOut * p.BfOut
                   + d * p.Tw * p.Tw * p.Tw) / 12.0;

        double zeIn = iz / yBar;
        double zeOut = iz / (D - yBar);

        double halfA = A / 2.0;
        double yp;
        if (halfA <= aIn)
            yp = halfA / p.BfIn;
        else if (halfA <= aIn + aWeb)
            yp = p.TfIn + (halfA - aIn) / p.Tw;
        else
            yp = D - (A - halfA) / p.BfOut;

        static double RectMomentAbout(double y0, double y1, double width, double yRef)
        {
            if (yRef <= y0) return width * (y1 - y0) * (0.5 * (y0 + y1) - yRef);
            if (yRef >= y1) return width * (y1 - y0) * (yRef - 0.5 * (y0 + y1));
            return width * (0.5 * (yRef - y0) * (yRef - y0) + 0.5 * (y1 - yRef) * (y1 - yRef));
        }
        double zp = RectMomentAbout(0.0, p.TfIn, p.BfIn, yp)
                  + RectMomentAbout(p.TfIn, p.TfIn + d, p.Tw, yp)
                  + RectMomentAbout(D - p.TfOut, D, p.BfOut, yp);

        double j = (p.BfIn * p.TfIn * p.TfIn * p.TfIn
                  + p.BfOut * p.TfOut * p.TfOut * p.TfOut
                  + d * p.Tw * p.Tw * p.Tw) / 3.0;
        double h = D - 0.5 * (p.TfIn + p.TfOut);
        double iIn = p.TfIn * p.BfIn * p.BfIn * p.BfIn / 12.0;
        double iOut = p.TfOut * p.BfOut * p.BfOut * p.BfOut / 12.0;
        double iw = (iIn + iOut) > 0 ? (iIn * iOut / (iIn + iOut)) * h * h : 0.0;
        return new SectionProps(A, iz, iy, zp, zeIn, zeOut, j, iw);
    }

    public static double Chi(double lambda, double alpha)
    {
        double phi = 0.5 * (1.0 + alpha * (lambda - 0.2) + lambda * lambda);
        double disc = Math.Max(0.0, phi * phi - lambda * lambda);
        return Math.Min(1.0, 1.0 / (phi + Math.Sqrt(disc)));
    }

    public static double LtFactor(double lambda) => lambda < 0.4 ? 1.0 : Chi(lambda, AlphaLt);

    public static double Reduction2026(double lam, double ly, double alpha)
    {
        double ratio = lam / ly;
        double phi = 0.5 * (1.0 + ratio * ratio * alpha * (ly - 0.2) + lam * lam);
        return Math.Min(1.0, 1.0 / (phi + Math.Sqrt(Math.Max(0.0, phi * phi - lam * lam))));
    }

    public static double Kv(double? c, double d)
    {
        if (c is null) return 5.35;
        double r = c.Value / d;
        return r < 1.0 ? 4.0 + 5.35 / (r * r) : 5.35 + 4.0 / (r * r);
    }

    public static double WebLimit86(double d, double? c, double epsW, double epsF)
    {
        if (c is null || c.Value > 3.0 * d)
            return Math.Min(200.0 * epsW, 345.0 * epsF * epsF);
        double serv = c.Value >= d ? 200.0 * epsW
                    : c.Value >= 0.74 * d ? 200.0 * epsW * d / c.Value
                    : 270.0 * epsW;
        double flLim = c.Value >= 1.5 * d ? 345.0 * epsF * epsF : 345.0 * epsF;
        return Math.Min(serv, flLim);
    }

    public static (double Kv, double Vpl, double TauB, double Vd) WebShear(double d, double tw, double fKpa, double eps, double? c)
    {
        double kv = Kv(c, d);
        double av = d * tw;
        double vpl = av * fKpa / Math.Sqrt(3.0);
        double tauB = fKpa / Math.Sqrt(3.0);
        if (d / tw > 67.0 * eps * Math.Sqrt(kv / 5.35))
        {
            double tauCr = kv * Math.PI * Math.PI * ESteel / (12.0 * (1.0 - Poisson * Poisson) * (d / tw) * (d / tw));
            double lamW = Math.Sqrt(fKpa / (Math.Sqrt(3.0) * tauCr));
            tauB = lamW <= 0.8 ? fKpa / Math.Sqrt(3.0)
                 : lamW < 1.2 ? (1.0 - 0.8 * (lamW - 0.8)) * fKpa / Math.Sqrt(3.0)
                 : fKpa / (Math.Sqrt(3.0) * lamW * lamW);
        }
        double vd = Math.Min(vpl, av * tauB) / Gm0;
        return (kv, vpl, tauB, vd);
    }

    public static (double By, double Bz) MemberInteraction9322(
        double ny, double nz, double lamZ, double lamLt, double mzRatio, double cmz,
        double cmLt = 1.0, bool staadPDelta = false, double myRatio = 0.0, double lamY = 0.0, double cmy = 1.0)
    {
        double kz = staadPDelta ? 1.0 : 1.0 + Math.Min(Math.Max(lamZ - 0.2, 0.0), 0.8) * nz;
        double ky = staadPDelta ? 1.0 : 1.0 + Math.Min(Math.Max(lamY - 0.2, 0.0), 0.8) * ny;
        double limited = Math.Min(lamLt, 1.0);
        double klt = Math.Max(0.0, 1.0 - 0.1 * limited * ny / (cmLt - 0.25));
        double minor = ky * cmy * myRatio;
        return (ny + minor + klt * mzRatio, nz + 0.6 * minor + kz * cmz * mzRatio);
    }

    public readonly record struct StationCapacities2007(
        double Eps, double F, double A, double Aw, double DWeb, double Tw,
        double Zp, double Ze, double Nd, double Pdz, double Pdy, double LamZ,
        double Vd, double Mfd, bool SlenderWeb, bool FlangesOnly, double Web86,
        double BfIn, double TfIn, double BfOut, double TfOut, double AfIn, double AfOut, double Hf,
        double FlangeIn, double FlangeOut,
        double McrIn, double McrOut, double Cmz, bool StaadPDelta,
        double LtbPlIn, double LtbPlOut, double LtbElIn, double LtbElOut,
        double MdF, double MdFe, double PdzF, double PdyF,
        double LtbFIn, double LtbFOut, double LtbFeIn, double LtbFeOut);

    public readonly record struct StationRatios2007(
        double Cls, double Shear, double Section, double Bending, double Linear, double BucklingY, double BucklingZ)
    {
        public double Max => Math.Max(Cls, Math.Max(Shear, Math.Max(Section, Math.Max(Bending, Math.Max(Linear, Math.Max(BucklingY, BucklingZ))))));
    }

    /// <summary>
    /// Precomputes force-independent IS 800:2007 station capacities (matches is800.capacities()).
    /// </summary>
    public static StationCapacities2007 ComputeCapacities2007(
        double D, Plates p, double fyMpa,
        double lIn, double lOut, double lY, double lZ,
        bool slenderWeb = false, double? c = null, bool sway = false, bool staadPDelta = false)
    {
        double f = fyMpa * 1000.0;
        double eps = Math.Sqrt(250.0 / fyMpa);
        var s = ComputeISection(D, p);
        double d = D - p.TfIn - p.TfOut;
        double rz = Math.Sqrt(s.Iz / s.A);
        double ry = Math.Sqrt(s.Iy / s.A);

        static (double Pd, double Lam) PdCurve(double L, double r, double alpha, double area, double fVal)
        {
            double lam = Math.Sqrt(fVal / (Math.PI * Math.PI * ESteel)) * L / r;
            return (Chi(lam, alpha) * area * fVal / Gm0, lam);
        }

        var (pdz, lamZ) = PdCurve(lZ, rz, AlphaB, s.A, f);
        var (pdy, _) = PdCurve(lY, ry, AlphaC, s.A, f);

        double afIn = p.BfIn * p.TfIn;
        double afOut = p.BfOut * p.TfOut;
        double hf = D - 0.5 * (p.TfIn + p.TfOut);
        var (_, _, _, vd) = WebShear(d, p.Tw, f, eps, c);

        double McrLen(double L)
        {
            double a = Math.PI * Math.PI * ESteel / (L * L);
            return Math.Sqrt(a * s.Iy * (GSteel * s.J + a * s.Iw));
        }

        double mcrIn = McrLen(lIn);
        double mcrOut = McrLen(lOut);

        static double LtbCap(double mcr, double bbZp, double fVal)
        {
            double lam = Math.Sqrt(bbZp * fVal / mcr);
            return LtFactor(lam) * bbZp * fVal / Gm0;
        }

        double ze = Math.Min(s.ZeIn, s.ZeOut);
        double zPl = Math.Min(s.Zp, 1.2 * ze);
        double zf = Math.Min(afIn, afOut) * hf;
        double mfd = zf * f / Gm0;
        double flIn = p.BfIn / (2.0 * p.TfIn);
        double flOut = p.BfOut / (2.0 * p.TfOut);

        bool flangesOnly = D > (p.TfIn + p.TfOut + 67.0 * eps * p.Tw);
        double web86 = 0.0, mdF = 0.0, mdFe = 0.0, pdzF = 0.0, pdyF = 0.0;
        double ltbFIn = 0.0, ltbFOut = 0.0, ltbFeIn = 0.0, ltbFeOut = 0.0;

        if (flangesOnly || slenderWeb)
        {
            double af = afIn + afOut;
            double yf = p.TfIn / 2.0 + hf * afOut / af;
            double iF = (afIn * p.TfIn * p.TfIn + afOut * p.TfOut * p.TfOut) / 12.0 + hf * hf * afIn * afOut / af;
            double zef = Math.Min(zf, iF / Math.Max(yf, D - yf));
            double zb = Math.Max(flIn, flOut) <= 9.4 * eps ? Math.Min(zf, 1.2 * zef) : zef;
            web86 = WebLimit86(d, c, eps, eps);
            mdF = zb * f / Gm0;
            mdFe = zef * f / Gm0;
            pdzF = PdCurve(lZ, rz, AlphaB, af, f).Pd;
            pdyF = PdCurve(lY, ry, AlphaC, af, f).Pd;
            ltbFIn = LtbCap(mcrIn, zb, f);
            ltbFOut = LtbCap(mcrOut, zb, f);
            ltbFeIn = LtbCap(mcrIn, zef, f);
            ltbFeOut = LtbCap(mcrOut, zef, f);
        }

        return new StationCapacities2007(
            eps, f, s.A, d * p.Tw, d, p.Tw,
            s.Zp, ze, s.A * f / Gm0, pdz, pdy, lamZ,
            vd, mfd, slenderWeb, flangesOnly, web86,
            p.BfIn, p.TfIn, p.BfOut, p.TfOut, afIn, afOut, hf,
            flIn, flOut, mcrIn, mcrOut, sway ? 0.9 : 1.0, staadPDelta,
            LtbCap(mcrIn, zPl, f), LtbCap(mcrOut, zPl, f), LtbCap(mcrIn, ze, f), LtbCap(mcrOut, ze, f),
            mdF, mdFe, pdzF, pdyF, ltbFIn, ltbFOut, ltbFeIn, ltbFeOut);
    }

    /// <summary>
    /// Fast zero-allocation IS 800:2007 station ratio check (matches is800.ratios() bit-for-bit).
    /// </summary>
    public static StationRatios2007 EvaluateRatios2007(in StationCapacities2007 c, double N, double V, double M)
    {
        double eps = c.Eps, f = c.F;
        bool pos = M >= 0.0;
        double flange = pos ? c.FlangeIn : c.FlangeOut;
        double reqArea = N / (f / Gm0);
        double r1 = reqArea / c.Aw;
        double r2 = reqArea / c.A;
        double web2 = Math.Max(105.0 * eps / (1.0 + 1.5 * Math.Max(r1, 0.0)), 42.0 * eps);
        double web3 = Math.Max(126.0 * eps / (1.0 + 2.0 * Math.Max(r2, 0.0)), 42.0 * eps);
        double dt = c.DWeb / c.Tw;
        double web = dt / web3;
        double va = Math.Abs(V), ma = Math.Abs(M);
        double critical = pos ? c.McrIn : c.McrOut;

        if (c.FlangesOnly || (c.SlenderWeb && web > 1.0))
        {
            double ac = pos ? c.AfIn : c.AfOut;
            double at = pos ? c.AfOut : c.AfIn;
            double fm = ma / c.Hf;
            double fc = N * ac / (ac + at) + fm;
            double ft = N * at / (ac + at) - fm;
            double fd = f / Gm0;
            bool elastic = dt > web2;
            double mf = elastic ? c.MdFe : c.MdF;
            double ml = Math.Min(mf, elastic ? (pos ? c.LtbFeIn : c.LtbFeOut) : (pos ? c.LtbFIn : c.LtbFOut));
            bool reduced = web > 1.0 || Math.Max(c.FlangeIn, c.FlangeOut) > 13.6 * eps;
            double cls = Math.Max(dt / c.Web86, flange / (13.6 * eps));
            if (!c.SlenderWeb) cls = Math.Max(cls, web);
            double sec = Math.Max(Math.Max(Math.Abs(fc) / (ac * fd), Math.Abs(ft) / (at * fd)),
                                  Math.Abs(N) / ((ac + at) * fd) + ma / mf);
            double mr = ma / ml;
            double pComp = Math.Max(N, 0.0);
            double ny = pComp / (reduced ? c.PdyF : c.Pdy);
            double nz = pComp / (reduced ? c.PdzF : c.Pdz);
            double lam = Math.Sqrt(Math.Min(1.0, (mf * Gm0) / critical));
            var (by, bz) = MemberInteraction9322(ny, nz, c.LamZ, lam, mr, c.Cmz, staadPDelta: c.StaadPDelta);
            return new StationRatios2007(cls, va / c.Vd, sec, mr, Math.Abs(N) / c.Nd + mr, by, bz);
        }

        double slender = Math.Max(c.SlenderWeb ? 0.0 : web, flange / (13.6 * eps));
        bool plastic = dt <= web2 && flange <= 9.4 * eps;
        double zEff = plastic ? Math.Min(c.Zp, 1.2 * c.Ze) : c.Ze;
        double md = zEff * f / Gm0;
        if (plastic && va > 0.6 * c.Vd)
        {
            double beta = Math.Pow(2.0 * Math.Min(va / c.Vd, 1.0) - 1.0, 2.0);
            md -= beta * Math.Max(md - c.Mfd, 0.0);
        }
        double mltb = Math.Min(plastic ? (pos ? c.LtbPlIn : c.LtbPlOut) : (pos ? c.LtbElIn : c.LtbElOut), md);
        double mr2 = ma / mltb;
        double pComp2 = Math.Max(N, 0.0);
        double ny2 = pComp2 / c.Pdy;
        double nz2 = pComp2 / c.Pdz;
        double lam2 = Math.Sqrt(Math.Min(1.0, (zEff * f) / critical));
        var (by2, bz2) = MemberInteraction9322(ny2, nz2, c.LamZ, lam2, mr2, c.Cmz, staadPDelta: c.StaadPDelta);
        return new StationRatios2007(slender, va / c.Vd, Math.Abs(N) / c.Nd + ma / md, mr2, Math.Abs(N) / c.Nd + mr2, by2, bz2);
    }

    public static StationRatios2007 CheckStation2007(
        double D, Plates p, double fyMpa,
        double lIn, double lOut, double lY, double lZ,
        double N, double V, double M,
        bool sway = false, double? c = null, bool slenderWeb = false)
    {
        var cap = ComputeCapacities2007(D, p, fyMpa, lIn, lOut, lY, lZ, slenderWeb, c, sway);
        return EvaluateRatios2007(in cap, N, V, M);
    }
}

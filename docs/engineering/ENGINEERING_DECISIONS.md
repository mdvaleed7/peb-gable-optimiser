# Decisions | 2026-12-18

## Independent shell and web review | India IS 800:2026 | 2026-12-18

Supplied October edition, no later amendments assumed. Use N and mm in
shell models, kN and m in portal code. Engineering hold. No calibration
to isolated local eigenvalues. For a 600 x 4 web and two 200 x 12 flanges,
fy=250 MPa, the uniform axial Table 2 / 10.8.2(d) strip width is 148 mm,
Ae=5392 mm2 irrespective of accompanying bending for the axial resistance
in 14.1, 14.3.2 and 16.3.2.2. The pure bending strip width is 468 mm.
15.2.1.1(a): omit the web for local N and M in shear-susceptible webs.
15.4.2.2(a) requires transverse stiffeners at supports. 15.6.1.1(b)(4):
c>3d is unstiffened; for 600 x 4 at fy=250 expect Kv=5.35,
Vd=93.777127 kN. Do not infer intermediate restraint from a mesh boundary.

Reference case: simple forks, equal end moments, uniform 600 mm flange
centres, 150 x 12.7 flanges, 9.5 web, E=210 GPa, nu=.30, L=6 m.
Independent pyCUFSM fundamental result 166.635 kNm. For old P12 rafter
20005 and P24 column 10004 at constant deep section, one-half-wave
strip results 557.38 and 3311.00 kNm. A shell can admit more half-waves.
Check mesh sensitivity, mode displacement and taper, not just eigenvalue.
Use the previous portal load matrix without changing 2007 behaviour.

## Short-beam investigation | IS 800:2026 India, supplied October text

No later amendments assumed. Annex E-1.1 permits specialist Mcr analysis;
it does not prescribe a web distortion factor. Compare rigid and flexible
web models, never fit a blanket penalty. Use kN and m. Independent targets:
Andrade, Camotim & Dinis (2007), Fig 3e and Table 5, centroid point load
on simple forks. Spacing between flange centrelines 0.600 m at midspan
(overall D=0.6127 m), symmetric tapers with end ratios .4/.6/.8/1.
E=210 GPa, nu=.30, 150 x 12.7 flanges, web 9.5 mm.
ABAQUS S4 Qcr in kN, Mcr=Qcr L/4:

* 6 m: 100.74, 112.31, 126.73, 141.27
* 9 m: 43.78, 46.58, 50.42, 54.78
* 12 m: 24.18, 25.32, 26.87, 28.67

Retain the prior 5% investigation threshold and independent review hold.
Compare all four illustrative portals again using unchanged actions and
search inputs. No modification of IS 800:2007.

## Taper and Class 4 correction | India, IS 800:2026 October, no later amendment assumed

Research only pending qualified review. Use kN, m, MPa. No inferred
extension of 15.2.1.1(a) to a Class 4 compression flange. The W4/F4
P12 vector (D 387.5 mm, N 45.6867 kN, M -89.1997 kNm, shear -16.038 kN)
must fail eligibility regardless of its sub-unity calculated stress.
Keep the effective-section stress and area as diagnostics.

Annex E-1.1 permits specialist analysis. Use a fork-ended thin-wall
eigenproblem over physical bracing intervals, normal loading through the
shear centre; preserve uniform reference moment and no gradient benefit.
Pre-code independent targets: 3 m prismatic 424 x 200 x 10 x 12 section
below: Pcry 3516.503494 kN, Pcrz 56384.772132 kN, Mcr 788.703970 kNm.
Published independent FE cross-check: Andrade et al. via Nijgh & Veljkovic,
Structures 24 (2020), Table 3: 12 m fork beam, centre point load at shear
centre, symmetric linear taper to 600 mm at midspan, 150 x 12.7 flanges,
9.5 web, support depths 360/480/600 mm: 75.96/80.61/86.01 kNm.
Compare at E=210 GPa, nu=.3, report deviations; 5% investigation threshold,
not an acceptance factor. Reversing a taper must leave eigenvalues unchanged.

**Review hold**: additional 6 m comparison exceeded 5% (see VALIDATION).
Do not calibrate a reduction from one benchmark. Require an independent
stability assessment of actual restraints, shear centre, cross-section
distortion and load position before use. Fork model does not cover crane
cantilevers. No change of design basis for IS 800:2007.

## India | IS 800:2026, fourth revision, supplied October text

No subsequent amendments assumed. Opt-in research mode for the plane welded
portal, not a change of basis for saved IS 800:2007 jobs. Qualified review
required before release or design use. STAAD IS800 LSD is NOT a 2026 check.

Pre-implementation independent targets (N, mm, MPa; report kN and kNm):

* Solid welded I, clear web 400 x 10 and two 200 x 12 flanges, fy 250,
  E 200000, nu .3. Outer rectangle minus voids: A 8800, Iz 257083733.333,
  Iy 16033333.333, Zp 1388800. ULS compression 440 kN and moment
  64.270933333 kNm produce web edges 100 and 0 MPa: r2=0, r1=412/424.
  Vd=524.863881 kN. Uniform pure bending, fork supports 3 m, free warping:
  Mcr=788.703970 kNm, alphaLT=.577532931, chiLT=.737658156, Md=232.831738 kNm
  (15.2.2; fm=1, flange-only warping inertia).
* Uniform compression, clear web 400 x 8 and same flanges: retain 296 mm
  of web per Table 2/Fig 2C; Ae=7168 mm2. A 320 x 10 flange retains
  272 mm at fy 250 on the conservative half-width convention.
* Table 18 elastic: ny=.4, nz=.2, lambda_y=.8, lambda_z=.5, CmLT=Cmz=1,
  Mz/Mdz=.5: y=.8893333333 and z=.73 (no minor-axis moment).
* Compare identical illustrative DL, imposed and wind inputs for the four
  validate_portals cases. Keep force agreement and resistance evidence separate.

Keep a separate linear algebra oracle below the frame and design checks. The permutation must be invisible to callers, including multi-column loads. Preserve station order, member reversals and the internal flange sign convention at export.

## Calculation audit: review hold

- India, IS 800:2007 (Table 3, 8.2.1.2, 9.2.2), IS 875 Part 2:1987 and Part 3:2015.
  Amendment applicability and project load combinations require qualified review. No release approval.
- Use mean compression of the signed member ends in both geometric stiffness calculations.
  This is a constant-force approximation within a sub-member. Reject an indefinite tangent,
  non-finite results or failure of the element-wise force iteration in 25 passes.
- Cap the compact bending modulus conservatively at 1.2 Ze. Do not extrapolate the high-shear
  reduction beyond Vd. Semi-compact I and tube checks retain Ze; compact tubes and the approximate
  angle model use conservative zero residual moment at shear exhaustion. The shear check remains active.
- Do not ignore small compression because another combination has high tension. For wind-only
  compression the 250 limit assumes deformations do not adversely affect stresses; confirm separately.
  Check the tube width interval against both chords. This is not a joint resistance check.
- Optimise the original mass objective plus explicit stiffener penalty. Full checks govern selection,
  not screened estimates. If no feasible point is found, return the best violation, not a feasibility claim.
- Preserve the distinction between internal station sizing and external verification. Do not calibrate
  a universal tapered capacity factor to one STAAD example. A tighter search target is a retry heuristic;
  acceptance still uses the original target and fresh STAAD results. See VALIDATION.md.

## Tapered capacity correction | 2026-12-13

India, IS 800:2007, Amendment 1 (January 2012), correction to 8.2.1.1:
[amendment](https://www.bnec.ac.in/assets/images/civil/Civildatabooks/IS.800.2007.pdf#page=11),
[methods (a) and (b)](https://law.resource.org/pub/in/bis/S03/is.800.2007.pdf#page=67),
[Bentley MTH](https://docs.bentley.com/LiveContent/web/STAAD.Pro-v2026.0.0/Help/en/topics/Design_Codes/Indian_Codes/r-stpst_IS800-2007_Design_Parameters.html).
Select (a) when d/tw > 67 epsilon, independent of shear demand or Table 2 class.
Do not take credit for combined web stress resistance under (b). Keep Class 4 opt-in
and the panel-specific shear and stiffening checks separate. Use MTH 2 for welded I members.

Independent target before editing the solver: T1, member 20001, deep end, LC 1002.
D = 675, tw = 8, bf = 125, tf = 12 mm, fy = 345 MPa. Clear web ratio 81.375
exceeds 67 sqrt(250/345) = 57.03. Flange couple Zpf = 125 x 12 x 663 = 994500 mm3;
gross Zp adds 8 x 651^2 / 4 = 847602 mm3. At LX = 2.512 m the saved STAAD 2026
report gives 189.418 kNm lateral buckling resistance, below 220.037 kNm demand.
The old internal pass must become a failure without using an empirical calibration.
Other amendments and project applicability remain subject to qualified review.

Table 2 classification remains separate from the shear-buckling trigger. Use the elastic
modulus of the flange rectangles when the flange or web is semi-compact; conservatively
retain the elastic limit for allowed Class 4 webs. KLT = Cmz = 1, flange area for axial
resistance and gross radii and torsional properties remain station approximations.
Use the [STAAD batch mode](https://docs.bentley.com/LiveContent/web/STAAD.Pro%20Help-v19/en/GUID-41FC0DB5-7C33-4B7E-95F1-2B7FD70F24EC.html)
and reject incomplete analysis output. Any lighter post-retry trim needs fresh verification.

## Overall member interaction | 2026-12-13 | review hold

India, IS 800:2007 including Amendment 1 (Jan 2012), 7.1.2, 7.3.2, 8.2.1.1(a),
9.3.2.2 and Table 18. Benchmark before changes: saved T1 TRACK 2, 10004, LC 1002
at 0 m, 500 x 6 web section with two 200 x 10 flanges (mm), fy 345 MPa,
LY/LX = 3 m, LZ = 6 m. A = 6880 mm2, Iy = 13341973.33 mm4, curve c:
Pdy = 1293.48 kN at the critical end (not the 1246 kN from the opposite end).
STAAD inputs to equation (i): 89.198/1293.48 + 0.9929 x 196.362/224.055
= 0.93914; previously 0.99424. Independent mechanical target with rectangular
flanges: Ze = 960533.33 mm3, Mcr = 742.590 kNm, lambdaLT = 0.66802.

Separate flange-only local resistance from overall buckling. Gross axial area
only for hole-free Class 1-3 sections; keep the reduced model for Class 4.
Use the uniform-moment bound CmLT = 1 for the portal UDL envelope, not an
inferred gradient over one mesh element. Use sway Cmz = 0.9 for portal columns,
retain 1 for rafters. No tension relief. Keep standalone bending and both
interaction equations. Verify mode, actual bracing and effective lengths before use.
No calibration to a STAAD ratio or approval of the design.
[Code text](https://www.bnec.ac.in/assets/images/civil/Civildatabooks/IS.800.2007.pdf#page=85).

The interaction assumptions here supersede the earlier KLT = 1 / flange axial area
approximation for Classes 1-3. See also [amended Table 18](https://www.bnec.ac.in/assets/images/civil/Civildatabooks/IS.800.2007.pdf#page=13).
The local flange check, separate shear check and Class 4 restrictions remain active.
Treat purlins, fly braces and girts as effective restraints only for these illustrations.
For five panels and fly_every = 2 the brace bays must be 2, 2, 1 from either eave;
the 50% splice snaps to panel 2 from either eave, not panel 2 from global left.

[STAAD parameters](https://docs.bentley.com/LiveContent/web/STAAD.Pro-v2026.0.1/Help/en/topics/Design_Codes/Indian_Codes/r-stpst_IS800-2007_Design_Parameters.html):
one LX per exported member, chosen from the peak bending or buckling interaction.
No single LX represents both signs under reversal. Do not drop either engine's decision
or average their results. Treat a rounded 1.000 FAIL as failure and allow a tighter retry.
When shake passes are enabled, try one wider catalogue flange on exterior columns
and re-trim; keep a better feasible incumbent. Stabilise the order of design variables
for repeat runs. No assurance of a global minimum.

## Member gap audit | 2026-12-13 | qualified review required

India, IS 800:2007 + Amendment 1 (January 2012), 8.2.1.1(a), 8.2.2, 9.3.1.1,
9.3.1.3 and 9.3.2.2. Before edits: P12 rafter 20005, LC 1001 at 7/12 of
the exported member from the deep end. D = 500 - 33.3 x 7/12 = 480.575 mm,
tw 5, flanges 150 x 8 mm, fy 345 MPa. d/tw = 92.915 > 67 epsilon.
Gross Ze = 731573.25 mm3, hence Md = 229.448 kNm, exactly the MTH 2 printout.
Its intermediate Ze 557084 mm3 instead gives 174.722 kNm. With identical
geometry and loads, MTH 1 gave Md 175.766 kNm at midpoint, UR 0.859.
MTH 2 at LX 1.100 m retained 0.661; LX 1.400 m gave 0.965 under 8.2.2.
The perturbed lengths are diagnostics only. No justification for using the
gross resistance under (a) or dropping the flange axial stress check.

Preserve both STAAD settings as separate files and require both checks on
eligible members. Explicit CMX and CMZ must reflect the uniform/sway assumptions.
Use the conservative linear N/Nd + M/Md with the Section 8 strength including
LTB in addition to flange-only stresses, not instead of them. The exemption
for lambdaLT < 0.4 excludes equality; cap the plastic slenderness numerator at
1.2 Ze fy. No change to restraint spacing to force agreement.
[Code](https://ramganga.org.in/uploads/iscode/is8002007forsteel.pdf#page=64)
and [STAAD parameters](https://docs.bentley.com/LiveContent/web/STAAD.Pro-v2026.0.0/Help/en/topics/Design_Codes/Indian_Codes/r-stpst_IS800-2007_Design_Parameters.html).

## Matched equation benchmarks | 2026-12-13 | review hold

India, IS 800:2007 + Amendment 1 (2012). SI: mm, MPa, kN, kNm. Before changes:
Session 10 rolled ISMB500 LC 1, E = 205000 MPa, fy = 250 MPa. Beam 5 m:
9.375 / 277.513 = 0.033782 versus printed 0.034; 142.32/400 = 0.356 is a
different check. Column 2 m, 100 kN, K = 1 and 2: minor capacities 1998.50
and 1081.26 kN; slenderness ratios divided by 180 give 0.316 and 0.633.
These reproduce example inputs, not recommended restraint or slenderness limits.

Welded P12 20005, LC 1001, TRACK 2 MTH 1: at 0.602993 m from the STAAD
start, 37.293 kN compression, 145.939 kNm bending. Expected 9.3.2.2(i)
0.859 and (ii) 0.858, distinct from local flange stress 0.879. MTH 2
reports (i) 0.661 at a different station with gross bending resistance.
Compare each equation only at its reported LC and location. Never use a
diagnostic ratio to waive either external failure or any internal limit.

P24 LC 1002 at 20004, 9.3.2.2(ii): expected 0.79608 with Kz = 1 after
PDELTA SMALLDELTA, vs 0.87047 with the additional amplification. See
[Bentley A26](https://bentleysystems.service-now.com/community?id=kb_article_view&sysparm_article=KB0112349)
and IS 800:2007 clauses 4.4.2-4.4.3. Use unity for the STAAD second-order
comparison only. Retain the amplified guard in sizing and acceptance until
local second-order effects between stations and Annex B are independently
reviewed. KLT is unchanged. Do not change effective lengths.

P24 20001 LC 1002, x = 0.669973 m: N = 144.957 kN, M = 646.871 kNm,
V = 177.289 kN. D = 675 mm at midpoint, tw = 8, flanges 250 x 16 mm.
[IS 800:2007 Table 2 note 5](https://ramganga.org.in/uploads/iscode/is8002007forsteel.pdf#page=29):
distinguish web alone from overall section. Use conservative web plastic
stress block r1 = N / (d tw fy / gamma_m0), overall r2 = N / (A fy / gamma_m0)
for compression, still no beneficial tension credit. These are classification
parameters, not the load share assumed for the flange stress check.
Before editing: d/tw = 80.375; r1 = 0.08985 vs r2 = 0.03516; compact limit
78.766 instead of 84.904. Expect semi-compact, not compact. TRACK 2 Md =
688.961 kNm and equation (i) = 0.982. Verify adopted stress interpretation
and local buckling before project use; not a pure compression design rule.

## Part A2 and web boundary controls | 2026-12-13 | review hold

India, IS 800:2007 + Amendment 1 (January 2012), Table 2 note 5 and
9.3.2.2. Before editing: Session 10 v2 Part A2, LC 1, ISMB500, P = 100 kN
compression, My = 2 and Mz = 20 kNm. E = 205000 MPa for this fixture only.
With fy = 250 MPa, d tw = 4749.12 mm2, A = 11100 mm2: r1 = 0.092649,
r2 = 0.039640. Plastic limit 76.877 vs actual 45.647. The document uses
the gross ratio for r1, which happens to give the same class. Independently
confirmed denominator convention in CSI ETABS 24 SFD-IS-800-2007, PDF p.44
(reverse CSI's axial sign). Table 2 gives stress definitions, not a worked
example. Retain gamma_m0 = 1.10 in sizing and no local buckling credit for
tension. Do not apply combined limits to a pure compression member.

First-order K=2 and LX=4 m, CmLT=0.6, Cmy=Cmz=0.9. Document target 0.185 /
0.116 with capped minor resistance. Fresh STAAD 2026 gives 0.180 / 0.113
with 59.091 kNm; K=1 LX=2 control 0.125 / 0.100. These are biaxial equation
benchmarks only, not evidence of out-of-plane frame analysis.

Independent LC 1 STAAD boundary runs: 2 m cantilevers, horizontal 120 kN,
fy 345 MPa, tw 8 mm, 250 x 16 mm flanges; uniform or 50 mm shallower at
tip. At d=643 mm compact -> semi-compact between 132 and 133 kN; at d=720
semi-compact -> slender between 455 and 456 kN. These transitions agree
with nominal fy (132.58, 455.16), not fy/1.10 (120.53, 413.78). Treat this
as measured behaviour for these runs, not an alternative code prescription.

Table 2 box web check, same edition and amendment, uniaxial in-plane
bending. Use both parallel webs for the web stress block: SHS 100 x 100 x 4
mm, flat-web approximation, Aw = 2 x 92 x 4 = 736 mm2. At 100 kN and
fy = 310 MPa, r1 = 110000 / (736 x 310) = 0.48212; r2 uses catalogue A.
This is an internal control, not an external verification of tube trusses.

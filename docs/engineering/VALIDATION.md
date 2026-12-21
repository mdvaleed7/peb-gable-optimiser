# Validation | 2026-12-18

## Web flexibility | IS 800:2026 | 2026-12-18

**Review hold.** The 6 m discrepancy is reduced. Independent finite
strips still find lower modes in thin webs. Check actual tapered members,
bracing, load position and local/global interaction before using these
sizes. Preliminary sizing only. No change to IS 800:2007.

### Four-span rerun

Illustrative inputs: 6 m eaves, 1:10 slope, 7.5 m bay, pinned bases,
fy/fu 345/490 MPa, no crane or intermediate stiffeners. LL/SDL in kN/m2
and basic wind speed in m/s: 12 m 1.50/0.25/33; 15 m 0.75/0.15/44;
18 m 0.75/0.15/50; 24 m 1.00/0.30/39. Six ULS combinations for 15 m,
18 otherwise. STAAD.Pro 2026 supplied second-order forces and linear
service displacements. The optimiser calculated the 2026 resistances.

Prior D/C = prior winner on saved STAAD actions with the corrected model
at 121 stations. New internal and replay peaks use 481 stations per
submember and 24 nominal buckling cells instead of 12. Replay uses STAAD
actions. Location is one governing replay member/LC/grid fraction.

| Span | Prior kg | Prior D/C | New kg | Internal | Replay | SLS | Location |
|---|---:|---:|---:|---:|---:|---:|---|
| 12 m | 1017.90 | 0.999824 | 993.05 | 0.979728 | 0.991599 | 0.69213 | 10104/1001/1 |
| 15 m | 1036.58 | 1.001185 | 1037.57 | 0.991266 | 0.991526 | 0.97563 | 20001/1002/0 |
| 18 m | 1283.65 | 0.999276 | 1283.65 | 0.999548 | 0.999281 | 0.93810 | 20107/1001/0.025 |
| 24 m | 2865.69 | 1.000086 | 2850.78 | 0.997102 | 0.998682 | 0.64795 | 20108/1001/1 |

No P-Delta warnings. Maximum normalised end-moment differences:
1.356%, 0.060%, 0.063%, 0.169%. Nominal 121-point replay peaks:
0.991598, 0.991521, 0.999276, 0.998681. The coarser search envelope
misses the 18 m interior peak. Of 11/13/14/16 final cheaper catalogue steps
screened, 4/0/0/1 passed internally but none passed replay. Local search
only; a different search path can find a lighter candidate even with
stricter checks. Repeat with `python validate_portals.py NEW_DIR 2026`.

### Short-beam discrepancy

[Andrade, Camotim and Dinis (2007), Fig 3e, section 4.3 and Table 5](https://doi.org/10.1016/j.compstruc.2006.08.079)
use flange centre spacing, not overall depth. The largest original
discrepancy was for a **prismatic** beam. The authors found that
restraining web distortion almost eliminated the prismatic discrepancy.
Our previous 223.916 vs 211.9 kNm (+5.67%) used D=600 mm. With h=600,
D=612.7, the rigid solver gives 227.08 vs 211.905 (+7.16%); the paper's
1D result is 151.28 x 6/4 = 226.92. Geometry alone masked some error.
The flexible model gives 213.919 (+0.95%) at 24 cells and 213.828
(+0.91%) at 48. No fitted multiplier or change to loads or steel strength.

[IS 800:2026 Annex E-1.1](https://www.civilengineeringweb.com/wp-content/uploads/2026/11/IS-800-2026.pdf#page=177)
allows specialist elastic analysis. These are modelling choices, not BIS
equations. Flange rotations can differ from the web chord. For web
displacement h f(s) a(x), s=0..1 across h, integrate plate bending with
Dplate=E tw^3/[12(1-nu^2)]. Condense the rotation mode s(1-s)(1-2s)
into twist stiffness. For the central point force only, include the
work of twist and mid-web displacement with s(1-s) and s^2(1-s)^2.
Uniform reference bending in the portal has no point force. Local h on
tapers, no full shell membrane or local buckling solution. This changes
the torsional eigenload too; the point-load results do not validate
axial resistance.

Solver (24 cells) / independent published S4 target Qcr L/4, kNm,
by end-to-mid h ratio. Shear-centre point load, simple forks, E=210 GPa,
nu=0.3, 150 x 12.7 mm flanges, 9.5 mm web.

| Span | 0.4 | 0.6 | 0.8 | 1.0 |
|---|---:|---:|---:|---:|
| 6 m | 150.622 / 151.110 | 166.231 / 168.465 | 188.213 / 190.095 | 213.919 / 211.905 |
| 9 m | 98.575 / 98.505 | 104.435 / 104.805 | 113.130 / 113.445 | 123.619 / 123.255 |
| 12 m | 72.612 / 72.540 | 75.852 / 75.960 | 80.496 / 80.610 | 86.063 / 86.010 |

Maximum absolute difference 1.33%. Mesh change 24 to 48 below 0.05%.
Run `python test_is800_2026.py`. Independent uniform sine-mode solution:
k=pi/L, Kf=G Jflanges k^2, Kw=Dplate(12/h+0.4 h k^2+h^3 k^4/210),
Kt=E Iw k^4+G Jweb k^2+Kf Kw/(Kf+Kw), Mcr=sqrt(E Iy Kt),
PcrT=Kt A/[k^2(Iy+Iz)]. Three numerical comparisons within 0.001%.
This tests implementation of the assumed energy, not the assumptions.

### Independent finite strips

pyCUFSM 0.2.0, uniform moment, one simply supported longitudinal half-wave,
linear midline bending stresses, 12 strips per flange and 24 through web.
6 m prismatic reference: 166.635 kNm vs 166.355 global (-0.17%).
This is a different moment diagram from the point-load benchmark.
Freeze the highest clear d/tw column and rafter at their deeper end over
the inner restraint length. Below: first strip mode / global model Mcr
(kNm), **not** tapered member capacities or D/C ratios.

| Span | Column | Rafter |
|---|---:|---:|
| 12 m | 578.62 / 591.57 | 557.38 / 4091.69 |
| 15 m | 872.96 / 912.10 | 739.45 / 793.99 |
| 18 m | 1301.44 / 1448.59 | 978.02 / 1081.31 |
| 24 m | 3311.00 / 5337.42 | 3554.99 / 5729.21 |

At 12 m the rafter strip mode has flange-junction displacement only
3.2% of peak lateral movement. At 24 m both are about 26%. These are
web-dominated, not equivalent rigid LTB modes. Even the 15 m rafter
shows a 7.38% gap. Do not substitute the first local eigenvalue directly
into a global reduction curve or assume effective widths capture all
coupling. A shell check with real taper, load introduction and restraints
is outstanding. The earlier 6% sensitivity was not a code rule.

## Superseded: rigid-web portal rerun | 2026-12-13

**Engineering hold. Not for construction.** STAAD.Pro 2026 supplied
P-Delta actions and linear service displacements, not 2026 resistances.
The optimiser's thin-wall model exceeded the 5% investigation threshold on
one short-beam benchmark. All four candidates exceed unity in a sensitivity
test. Neither the old nor the new sizes are approved designs.

### Optimisation

Same illustrative inputs as the historical comparison below. ULS actions
are simultaneous. Mass includes frame steel, not secondary or connection
steel. Previous D/C = previous 2026 geometry re-evaluated internally, now
governed by z buckling in each case. The 12, 15 and 24 m previous designs
also triggered the flange eligibility rejection. No such rejection in the
selected candidates. Nominal = peak station ratio including classification
on STAAD forces, 121 points per submember; SLS uses STAAD displacements.
Sensitivity = same actions and sections, 24-cell mesh with Mcr reduced 6%
as a stress test ONLY, not an IS factor or a bound on model error.

| Span m | Previous kg | Previous D/C | New kg | Nominal | SLS | Sensitivity |
|---:|---:|---:|---:|---:|---:|---:|
| 12 | 979.61 | 1.26237 | 1017.90 | 0.99576 | 0.38903 | 1.02548 |
| 15 | 986.17 | 1.13613 | 1036.58 | 0.99758 | 0.98585 | 1.02415 |
| 18 | 1252.95 | 1.15386 | 1283.65 | 0.99852 | 0.93810 | 1.02510 |
| 24 | 2578.85 | 1.13233 | 2865.69 | 0.99954 | 0.65481 | 1.01525 |

Strength peaks on STAAD actions in span order: y 0.99576, y 0.99758,
z 0.99513 and z 0.99954. The 18 m classification/geometry check governs.
Maximum normalised end moment differences: 1.398%, 0.337%, 0.063%,
0.173%. No P-Delta warnings. 11/13/14/17 cheaper single catalogue
steps screened; 2/1/0/0 survived internally, none survived STAAD replay.
This is a local search. The 24 m margin is only 0.046% nominal.

### Independent checks

- IS 800:2026 10.8.2(d), Fig 2C, Table 2 and 15.2.1.1(a): former
  P12 station, D=387.5, tw=4, bf=150, tf=6 mm, fy=345 MPa,
  N=45.68667 kN, M=+/-89.19969 kNm. Separate N-mm rectangular strip
  sum gives Ae=3188.747 mm2, e=3.975 mm, Zeff=408036.52 mm3;
  max absolute fibre stress ratio 0.744109 including Ne. Diagnostic
  only: Class 4 flange with shear-susceptible web, eligibility ratio
  1.079719, rejected. In pure compression two 320 x 10 flanges and a
  600 x 4 web at fy=250 retain 2(272)(10)+148(4)=6032 mm2.
  No IS 801 post-buckling or alternative combined plate method claimed.
- Prismatic Euler y/z, torsion and uniform Mcr: within 0.001% of
  closed form. For stepped pin-ended EI and 4EI over 1 and 2 m, the
  two quarter sines meet with zero slope. Both axes agree with
  pi^2 EI / (2 m)^2 to 0.00226% (12 cells), 0.00015% (24 cells).
- [Nijgh and Veljkovic, Table 3, Andrade FE column](https://pure.tudelft.nl/ws/portalfiles/portal/70194446/1_s2.0_S2352012420300497_main.pdf#page=9):
  symmetric taper to 600 mm at centre, 150 x 12.7 mm flanges, 9.5 mm
  web, E=210 GPa, nu=0.3. Centre point load through shear centre.
  Values ordered by support depth 360/480/600 mm. At 12 m calculated
  75.823/80.427/85.995 versus 75.96/80.61/86.01 kNm (within 0.23%).
  At 6 m calculated 173.636/196.670/223.916 versus 168.5/190.1/211.9
  kNm (+3.05%, +3.46%, **+5.67%**). Refinement to 24 cells changes
  the last result to 223.915, so refinement alone does not resolve it.
  Rigid cross sections omit distortion; the cause is not established.
- Selected portal meshes: doubling 12 to 24 nominal cells changes
  elastic critical actions by at most 0.040%. Dense STAAD-action peaks
  at 24 cells: 0.995763/0.997577/0.998524/0.999542. Sampling and
  mesh checks are not independent resistance validation.

### Limits

Annex E-1.1 directs tapered Mcr to specialist analysis. This implementation
uses a thin-wall Hermite eigenproblem with taper warping (paper eqs 16-17),
gross symmetric elastic profiles and local effective resistance. Pcrz spans
the whole column or half-rafter; Pcry and PcrT use inner restraint intervals.
Mcr and corresponding weak-axis reference follow the compression side.
Uniform reference actions, assumed effective forks, free warping, loading
through the shear centre. Local isolated-station regression values without
a profile are not frame capacities. Validate brace stiffness, real moment
diagrams, load height, distortion, steps, torsion and interaction using
an independent model before design use. No crane cantilevers in 2026.
Run `python test_is800_2026.py` for arithmetic checks and the hold, and
`python validate_portals.py NEW_DIR_2026 2026` for new STAAD runs.

## Superseded: earlier IS 800:2026 welded portal comparison | India

Historical record only. The P12 flange-pair result, local prismatic
stability assumptions and previous 2026 mass comparison below are obsolete.

**Research sizing only.** The 2026 mode is a new implementation, not a
certified design or a Bentley resistance result. It is not a general
implementation of every provision of IS 800. Do not issue for construction.

### Matched example inputs

The four previously verified 2007 inputs match the 2026 inputs apart from
the edition. Their saved geometry, internal strength ratios and mass were
replayed and reproduced. The 2007 column below uses the earlier optimisation,
including its separate STAAD code check; it was not re-optimised here.
2026 was optimised afresh, with STAAD.Pro 2026 P-Delta and linear service runs.
Pinned exterior bases, eaves 6 m, slope 1:10, bay 7.5 m, welded symmetric
I plates, fy/fu 345/490 MPa, no intermediate stiffeners or crane. LL and
SDL are kN/m2 on plan and slope respectively; Vb is m/s. Collateral load
0.10 kN/m2, wall load 0.10 kN/m2, self weight on. Illustrative Cpe;
P15 uses one wind direction and +0.2 internal pressure, the others both
directions and +/-0.2. Target 1.0. Do not infer a span trend from different loads.

| Span m | LL | SDL | Vb | 2007 kg | 2026 kg | Change | 2007 dense | 2026 dense | 2026 SLS | Max moment difference |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| 12 | 1.50 | 0.25 | 33 | 1081.51 | 979.61 | -9.42% | 0.99404 | 0.99780 | 0.54402 | 0.313% |
| 15 | 0.75 | 0.15 | 44 | 1125.50 | 986.17 | -12.38% | 0.98642 | 0.99619 | 0.98808 | 0.333% |
| 18 | 0.75 | 0.15 | 50 | 1467.16 | 1252.95 | -14.60% | 0.99465 | 0.99373 | 0.97210 | 0.527% |
| 24 | 1.00 | 0.30 | 39 | 2843.81 | 2578.85 | -9.32% | 0.99829 | 0.99667 | 0.80860 | 0.163% |

Dense = peak of the corresponding local station checks on STAAD actions,
121 equally spaced samples per submember per ULS, not Bentley CHECK CODE.
Moment difference = maximum over load cases of max absolute end moment
difference divided by that case's peak absolute STAAD end moment. SLS is
the largest service ratio using STAAD displacements. No divergence warnings
in the four selected analyses. 86 submembers, 6 ULS cases for P15, 18 each
otherwise. The dense pass is a sampling check, not independent resistance
verification. At 12 m the finer peak is 0.997801 at member 20101, LC1002,
grid fraction 0.79167, versus 0.997574 on the 12-interval replay.

The old geometries evaluated with 2026 give internal peaks 1.000552,
1.007261, 1.000022 and 1.023130 in span order. The new geometries evaluated
with the default 2007 options give 1.4213, 1.5284, 1.6725 and 1.6260
including classification. This is **not** a general steel saving: the 2007
default rejects Class 4; the new search permits effective sections and changes
the service envelope. Do not exchange the designs between editions.

### Independent checks and optimisation limits

Run `python test_is800_2026.py` without STAAD. Pre-set targets are in
ENGINEERING_DECISIONS.md. The supplied standard, printed pp. 54-55,
Tables 8(C/D), gives 0.661 and 0.600 for curves b/c at KL/r=80 and
fy=250 MPa. Also checked high shear, pure and combined actions, moment
reversal, stiffener geometry, and old-file defaults. The four regression
vectors below were separately calculated in N-mm outside Python: gross
rectangle minus voids, sum two retained web strips and two flange rectangles,
shift to the effective centroid, then use the smaller root of the reduction
quadratic. This verifies arithmetic under the same interpretations, not
independent confirmation that those interpretations apply to the frame.

| Span | Member / LC / grid | W/F class | Ae mm2 | Pdy kN | Mlt kNm | Governing D/C |
|---:|---|---|---:|---:|---:|---|
| 12 | 20005 / 1001 / 4.16667 | 4/4 | 3188.747 | 818.075 | 98.200 | section 0.997574 |
| 15 | 20001 / 1002 / 0 | 4/1 | 5097.290 | 946.561 | 237.179 | y 0.996189 |
| 18 | 20003 / 1002 / 2 | 4/3 | 3803.207 | 648.895 | 102.781 | y 0.993726 |
| 24 | 10004 / 1002 / 4 | 4/3 | 10918.931 | 2540.161 | 889.979 | y 0.996671 |

For example P12 uses D=387.5 mm (not the rounded 388 in the report),
150 x 6 flanges, 4 mm web, P=45.68667 kN, |M|=89.19969 kNm.
The centroid moves 3.975 mm. The local flange-pair check includes |P|e.
P24 torsional buckling limits Pdy to 2540.16 kN, below the flexural-only
2700.00 kN. The torsion calculation assumes fork supports and dy=0.

Tests of cheaper single catalogue reductions: 11, 14, 14 and 16 respectively.
None of the final alternatives passed both calculations. At 18 m the
first lighter alternative failed at 1.00348, the second passed at 0.99373,
then one more reduction failed at 1.00652. The verified trim now continues
after a rejection. This is local search, not proof of a global minimum.
The comparison used the search and subsequent explicit reduction runs;
folder names and the search path may differ on a repeat.

### Review boundary

- 10.7/10.8, Table 2 and Fig 2C: use gross elastic stress gradient, r1 on
  overall depth and r2 on web edges; use half the flange width, no weld
  credit. Deduct excess width without post-buckling credit. Retain symmetric
  web bands and the full tension flange. Review combined-stress Class 4
  deductions, especially when both elements are slender. No IS 801 model.
- 14-16: use the smaller retained flange for the local 15.2.1.1(a) couple
  and symmetric warping/torsion estimate. This is an engineering assumption
  where the compression flange itself is Class 4; 15.2.1.1 explicitly names
  Classes 1-3 flanges. It is not confirmation of applicability. Gross frame
  stiffness, effective resistance. Review shear lag, load height and restraint
  stiffness, full-length tapered stability and combined high shear separately.
- Normal loading, effective braces, local prismatic Mcr, fm=CmLT=1,
  Cmz=0.9 columns and 1 otherwise; no moment-gradient benefit. Table 18
  short plastic Kyz cap as printed, with a separate pure bending limit.
  Table 3 uses 180 for any compression, no wind-only relaxation.
  Frame buckling computed for each ULS; 2D second-order analysis only.
- This matrix does not qualify crane brackets, panel tension fields,
  anchorage or stiffener detailing. No truss mode in 2026. Connections,
  holes, weld capacity, support stiffeners, longitudinal bracing, fatigue,
  seismic, durability, fire and erection design require separate checks.
  Verify actual steel grade by plate thickness, applicable amendments,
  site loads and all system assumptions with the responsible engineer.

Repeat separately with `python validate_portals.py NEW_DIR_2007 2007`
and `python validate_portals.py NEW_DIR_2026 2026` (installed STAAD required).
The station CSV uses m, kN, kNm, m2 and m3 except D_mm; rows are station
envelopes, not independent maxima of the component forces.

`python test_model.py` passed. New check: two unit springs in series, left fixed. Unit tip and middle loads give displacement columns (1,2) and (1,1); K times the first restores (0,1). Existing pinned portal, L=20 m, h=6 m, nearly flat, equal EI, 10 kN/m: reference knee magnitude 277.778 kN m, FE 277.387 within 1%. Section properties, equilibrium and reversed members passed.

## Calculation and search audit | 2026-12-13

India. SI: m, kN, kNm, MPa, kg; fabrication dimensions in mm. Preliminary checks only.
Basis and assumptions: [engineering decisions](ENGINEERING_DECISIONS.md).
Reference extracts: IS 800:2007 [Table 3](https://law.resource.org/pub/in/bis/S03/is.800.2007.pdf#page=34),
[8.2.1.2](https://www.bnec.ac.in/assets/images/civil/Civildatabooks/IS.800.2007.pdf#page=67)
and [9.2.2](https://www.bnec.ac.in/assets/images/civil/Civildatabooks/IS.800.2007.pdf#page=84).
Amendments not independently verified.

All five commands passed locally: `python is800.py`, `python test_model.py`,
`python test_optimiser.py`, `python app.py --selftest`, `python test_runner_plumbing.py`.

- 44 m/s: 0.6 x 44^2 / 1000 = 1.1616 kPa. Reduction 0.9 x 0.8 x 0.9 < 0.7, so 0.81312 kPa.
- Four equal wheels at -2, 0, 2, 4 m on two 6 m bays: influence 2/3 + 1 + 2/3 + 1/3 = 8/3,
  not 2. This is the interior reaction, not an end support or a continuous runway.
- Dense gravity eigenvalue and sparse result agree within 1e-8 relative on the two-span seed.
  They share the element model; this tests assembly and solution, not the theoretical formulation.
  Forcing a single iteration gives an explicit nonconvergence failure.
- Scalar and vector section tests cover shear exhaustion and overrun. Regression tests also
  cover dropped STAAD results, failure, divergence, failed re-knotting, service limits and retries.

### Independent catalogue search

T1 in test_optimiser.py: 15 m pinned portal, eave 6 m, slope 1:10, bay 7.5 m, fy 345 MPa,
default gravity loads, one +X wind case, wall coefficients 0.7/-0.3, roof -0.9/-0.4, Cpi +0.2.
Illustrative coefficients only. Fixed rafter knots 0/0.5/1, column 0/1, web 8, flanges 200 x 10.
Enumerate five depths in {350,450} without the search or encoding logic. Of 32 designs,
14 pass the internal evaluator. The optimiser matches the minimum: rafter 450/350/350,
column 350/450. Hand mass = 7850 [12(0.004 + 0.008 x 0.380) +
2 hypot(7.5,0.75)(0.004 + 0.008 x 0.355)] = 1472.595 kg.
Enumeration independently checks selection, not feasibility. Only the winner was run in STAAD
for this restricted catalogue.

### Historical STAAD.Pro 2026 cross-check (before the tapered correction)

Separate headless ULS PDELTA and SLS runs, 20 members per frame. Same T1 loads above.
The six-section runs use the unrestricted catalogue, one worker and one shake pass.
Moment difference = maximum over cases of max absolute end-moment difference / peak STAAD
absolute end moment in that case. Ratios in the two internal columns include serviceability.

| Trial | kg | Internal | Internal on STAAD results | STAAD code max | Failed members | Moment difference |
|---|---:|---:|---:|---:|---:|---:|
| Restricted winner | 1472.595 | 0.9014 | 0.9038 | 0.897 | 0 | 0.338% |
| Six-section first pass | 1085.815 | 0.9949 | 0.9979 | 1.349 | 10 | 0.192% |
| Retry target 0.995/1.349 | 1301.948 | 0.8827 | 0.8756 | 0.939 | 0 | 0.264% |

The first six-section trial is **rejected**. Member 20001, LC 1002, Mz 220.037 kNm:
STAAD reports section Zpz 1842 cm3 but bending intermediate Zp 994.5 cm3 and a governing
9.3.1.1 ratio 1.349. Matching forces does not resolve the different tapered resistance models.
The retry passed all 20 STAAD checks. Replaying both rounds reproduced identical ULS/SLS
input files and decisions. The retry is not proof of the lightest externally passing solution.

## Tapered-member revalidation | 2026-12-13

The earlier false pass was a resistance error. For 20001 at the deep end the engine used
the gross properties below the Class 4 boundary, without the combined web check of method (b).
The amended 8.2.1.1 trigger is independent of that boundary. See [the design decision](ENGINEERING_DECISIONS.md).
Gross Zp = 1842.102 cm3; flange pair Zp = 994.500 cm3. At the exported LX of 2.512 m,
the revised internal 8.2.2 capacity is 189.41792 kNm versus 189.418 kNm in TRACK 2.
220.037 kNm exceeds both. The reported STAAD 9.3.1.1 ratio is consistent with
(220.037 / 189.418)^2 = 1.3494. Do not interpret all interaction ratios as M/Md.

Reproduction: use T1 above and the seed in test_optimiser.py, default options, no crane,
`optimise_verified(S, folder, workers=1)`, target 1.0. SProStaad 2026, MTH 2, ULS PDELTA
and linear SLS. Tabulated internal maxima include serviceability; STAAD code maxima do not.

| Trial | Mass kg | Internal | Internal on STAAD forces | STAAD steel | STAAD failures |
|---|---:|---:|---:|---:|---:|
| Original false pass, rechecked | 1085.815 | 1.378273 | 1.379800 | 1.349 | 10/20 |
| Corrected unrestricted search | 1158.296 | 0.993964 | 0.994243 | 0.939 | 0/20 |

The control now rejects all ten STAAD failures plus four more. An intermediate 1156.403 kg
trial was also rejected (1.012512) after accounting for semi-compact web classification.
The selected design has 200/500 mm columns, plates 6x200x10, and 700/400/400/400/400/450/450 mm
rafter depths in six equal segments, plate pairs 8x150x10, 4x150x8 and 5x150x8 (tw x bf x tf).
No divergence warnings; maximum relative end-moment difference 0.285%. STAAD wind drift
39.448 mm versus 40 mm allowed (LC 2002); internal drift 39.759 mm. Very little margin.

Both steel checks govern at column 10004, LC 1002, on STAAD forces. The internal interaction
is 89.20 / 752.023 + 196.36 / 224.250 = 0.994243. STAAD reports bending capacity 224.055 kNm,
minor-axis compression capacity 1246 kN at the other end, and KLT 0.9929. The internal model
uses flange area for axial resistance, gross radii, KLT = 1 and Cmz = 1. This is deliberately
not a numerical clone of STAAD's member checks. Internal strength peak on internal forces: 0.992307.

With the full catalogue, 1095 full trials and no retry were needed. All 14 distinct, lighter,
single-step reductions were infeasible on a separate internal rerun. The 32-design restricted
enumeration still gave 14 feasible designs and the same 1472.595 kg optimum. A separate
120-interval sweep per member reproduced the final governing ratios with both sets of forces;
it shares the capacity model and is not an independent stability solution.

## Member interaction and search revalidation | 2026-12-13

Supersedes the above tapered results for the current engine. See
[assumptions and independent target](ENGINEERING_DECISIONS.md). At the previous T1
10004 deep end, LC 1002, use 89.198 kN and 196.362 kNm from TRACK 2. Gross Pdy =
1293.480 kN, not 752.023 kN. With the uniform CmLT bound, KLT = 0.99386 and
Md = 224.250 kNm. Equation (i) gives 0.939220 versus STAAD 0.939 (previously
0.99424 using rounded forces). Equation (ii) gives 0.83877 versus 0.833.
The former convenience maximum includes drift and class, not just steel strength.

Run `python validate_portals.py NEW_FOLDER` with STAAD.Pro 2026. Single pinned spans,
6 m eaves, 1:10 slope, 7.5 m tributary bay, 345 MPa steel, no crane, no Class 4,
no tension field. LL on plan and SDL on slope in kPa, plus self weight, collateral
0.10 kPa and wall 0.10 kPa. Vb in m/s. P15 repeats T1 wind (+X, Cpi +0.2);
others include both transverse directions and Cpi +/-0.2, notional loads and uplift.
Illustrative Cpe only. P12 has five panels per slope and retains two taper zones.
The other spans use six. One worker. ULS PDELTA and separate linear SLS.

| Span m | LL / SDL | Vb | ULS | kg | Internal steel | On STAAD forces | STAAD steel | SLS on STAAD | End M diff | Passed |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| 12 | 1.50 / 0.25 | 33 | 18 | 1081.506 | 0.987097 | 0.994045 | 0.995 | 0.4260 | 0.803% | 18/18 |
| 15 | 0.75 / 0.15 | 44 | 6 | 1125.501 | 0.992705 | 0.986416 | 0.985 | 0.9823 | 0.345% | 20/20 |
| 18 | 0.75 / 0.15 | 50 | 18 | 1467.160 | 0.993051 | 0.994650 | 0.995 | 0.9834 | 0.244% | 22/22 |
| 24 | 1.00 / 0.30 | 39 | 18 | 2843.809 | 0.996435 | 0.998292 | 0.985 | 0.5923 | 0.203% | 26/26 |

All five automated suites passed, including the original rejected control and the
32-design restricted search (14 feasible, same 1472.595 kg minimum). Both ULS and SLS
inputs matched on byte-for-byte replay. No selected run had a divergence warning.
Sampling 120 intervals per sub-member with both sets of forces reproduced the peaks;
this checks station coverage, not an independent capacity model. In span order,
12/13/15/17 distinct lighter single-step candidates were tested. Only one passed
internally: P12 at 1075.1 kg. Its fresh STAAD verification failed four members
(peak 1.006); retain 1081.506 kg. P18 initially passed STAAD at 0.996 but reached
1.002 internally on STAAD forces and required a retry. P15's alternate width reduced
the cold-start 1211.7 kg to 1125.5 kg, 2.83% below the prior verified 1158.296 kg.

**Residuals requiring review.** Frame peak differences are not member tolerances.
Largest absolute member envelope differences in span order: 0.218, 0.151, 0.137, 0.139.

- P12 rafter 20005: local flange check 0.879 vs 0.661 overall in STAAD. At its
  reported station TRACK 2 lists Ze = 557.084 cm3 but Md = 229.448 kNm. The
  printed flange modulus times 345/1.1 gives only 174.72 kNm. Do not increase
  resistance to reproduce that output. Confirm the supported branch with Bentley.
- P15 20003: wind reversal LC 1006, STAAD section 0.969 (24.60 kN tension,
  51.90 kNm, Md 55.031 kNm at LX 2.512 m). Internal outer flange LX 1.256 m;
  internal compression interaction LC 1002 controls at 0.818, STAAD equation (i)
  gives 0.817. One LX cannot resolve both signs. Check actual restraint details.
- P24: internal rafter 20002 equation (ii) 0.9983, STAAD 0.974 for this member;
  STAAD peak is a column. STAAD prints CMZ 0.9, whereas rafters use 1 internally.
  Do not assume sway reduction on every member. The results are close to limits.

## Individual member comparison

2026-12-13, STAAD.Pro 2026 TRACK 2, IS 800:2007 + Amendment 1, same four illustrative
portals as above. This rerun supersedes their code ratios, not their load assumptions.
See [basis and diagnostic trials](ENGINEERING_DECISIONS.md#member-gap-audit--2026-12-13--qualified-review-required).
The primary ULS file uses MTH 2. The second uses MTH 1. No other difference between
the two files. Export CMX 1, CMZ 0.9 for columns and 1 for rafters. Compare identical
printed end forces, require both external checks plus internal ULS and SLS. For each
member, STAAD below means the higher ratio, not the closer one.

| Span m | kg | Internal on STAAD forces | STAAD | Max member gap | Max gap at single LX | Both settings pass |
|---|---:|---:|---:|---:|---:|---:|
| 12 | 1081.506 | 0.994045 | 0.995 | 0.01981 | 0.01981 | 18/18 |
| 15 | 1125.501 | 0.986416 | 0.986 | 0.15119 | 0.00143 | 20/20 |
| 18 | 1467.160 | 0.994650 | 0.995 | 0.05894 | 0.01754 | 22/22 |
| 24 | 2843.809 | 0.998292 | 0.985 | 0.07450 | 0.07450 | 26/26 |

The frame columns are maxima of welded I strength, not necessarily on the same
member. Gap = largest absolute difference of per-member envelopes. The single LX
column substitutes the exported length for both moment signs for diagnosis only.
It does not change the selected design. Ratios are dimensionless, N in kN, M in kNm.

- P12, 20005/20101. Original 0.87881 vs 0.661: STAAD MTH 2 used gross Ze in
  8.2.1.2 despite the smaller flange intermediate Ze. MTH 1 instead returned
  0.859. No gross credit in the internal design. At 20005, LC 1001, x = 0.603 m
  from the deep end, N = 37.293, M = 145.939. At D = 483.35 mm the two rectangles
  give Ze = 561032 mm3, Md = 175.960. Equation 9.3.2.2(i) = 0.85830 vs 0.859;
  local flange stress = 37.293/(2400 x 0.345/1.1) + 145.939/175.960 = 0.87893.
  The remaining difference is retained. No assertion of a universal STAAD defect.
- P15 20003: 0.81781 vs 0.969. The governing internal combination is gravity;
  under uplift LC 1006 the outer flange has 1.256 m restraint rather than the
  exported 2.512 m. Replaying that LX gives 0.96832. Likewise P18 10001 goes
  from 0.51906 to 0.57791 vs 0.578, LC 1015. Confirm actual braces and girts.
- P24 20004, LC 1002: Pdz = 979.711, Mdz = 215.418 match independently.
  nz = 139.326/979.711, mr = 140.855/215.418. TRACK 2 Kz = 1 gives nz+mr =
  0.79608. At lambda_z = 1.2924, 9.3.2.2(ii) with Cmz = 1 gives Kz = 1+0.8nz =
  1.11377 and UR = 0.87047. Retain this higher result; review second-order
  assumptions with a qualified engineer before any change. Mirrored 20106 agrees.

All five automated suites passed. All 86 members passed both settings, end
forces agreed between settings, no divergence warnings, 120-interval sweeps
passed on both sets of actions. Byte-for-byte replay of all selected analysis
inputs reproduced the checks and added the critical station breakdown using
rounded TRACK 2 forces and locations. All four selected masses were unchanged.
57 distinct lighter one-step reductions tested; only the P12 trim passed internally
and it failed four STAAD checks (peak 1.007). P18 first trial again failed the
internal recheck. No unrestricted global minimum or project approval implied.

## Workbook controls and matched TRACK 2 comparisons | 2026-12-13

India, IS 800:2007 + Amendment 1 (2012); [basis](ENGINEERING_DECISIONS.md#matched-equation-benchmarks--2026-12-13--review-hold).
Run `python is800.py` for the Session 10 control values. They are transcribed
fixtures using the solver reduction curve, not a full validation of the workbooks.
No Excel installation or workbook is required. ISMB500, fy 250 MPa:

- Excel_Beam_Validation_Corrected.xlsx, Beam Validation H103:H104 and B99:B106:
  277.513 kNm at the shear centre, 246.318 kNm for the sheet's alternate
  top-flange load model. At 9.375 kNm the strength ratios are 0.034 and
  0.038. The report's 0.356 uses slenderness, not flexure. Reproducing its
  400 limit is not endorsement for a compression flange (Table 3).
- Excel_Column Validation_Corrected_v2.xlsx, Column Validation B63:B72:
  100 kN axial, 2 m, K = 1 gives 1998.501 kN and 0.050, K = 2 gives
  1081.264 kN and 0.092. Slenderness ratios / 180 are 0.316 and 0.633.
  Do not infer end restraint from the workbook note. Neither control tests N+M.

Run `python validate_portals.py NEW_FOLDER` with STAAD.Pro 2026 for the
welded cases. Same four load sets above. Final verification adds 12 intervals
along tapered members to the existing stations on STAAD end forces. The
separate 120-interval check covers both force sets. Both interpolate interior
forces from the ends; neither substitutes for an independent second-order solver.

- `members.csv`: envelope_gap compares the design envelope on STAAD actions
  with the higher STAAD result. Different combinations, locations, restraint
  lengths, local flange stresses and an extra amplified guard can govern.
- `interactions.csv`: one row per member **per method**. Match TRACK 2's LC,
  location and equation to the critical action vector. Use one exported LX,
  Kz = 1 in PDELTA, and retain KLT. A blank is not a zero difference. A
  governing-method tie uses MTH 2; tied equations are not guessed.
  Neither comparison replaces the design checks.

P12 20005 illustrates why the old 0.218 difference is not a correction factor.
Local flange envelope 0.87881 minus 0.661 = 0.21781. At x = 0.703491 m,
LC 1001, the MTH 2 result reconstructs as 37.506/1235.174 +
0.9985 x 144.972/229.448 = 0.66125. That capacity matches gross Ze.
The flange-only equation at this same point gives 0.85795, not 0.661.
At x = 0.602993 m MTH 1 gives 37.293/1238.168 +
0.9985 x 145.939/175.766 = 0.85918; the independent station result with
rectangular flange properties is 0.85830. Do not use the smaller MTH 2
capacity utilisation as a substitute for the flange check.

P24 20004 LC 1002 gives 0.79608 vs 0.796 in the PDELTA comparison, not
0.87047 (additional sizing guard). At 20001 / 20109 the Table 2 correction
changes the midpoint from compact to semi-compact, shifting the matched
9.3.2.2(i) result from 0.96213 to 0.98074 vs 0.982. The reported capacity
688.961 kNm differs from the rectangular flange calculation 689.845 kNm.

Final fresh searches and live STAAD runs after the Table 2 correction:

| Span m | kg | Members | Internal on STAAD | STAAD | Envelope gap | Matched governing gap | Matched both methods, worst |
|---|---:|---:|---:|---:|---:|---:|---:|
| 12 | 1081.506 | 18 | 0.994045 | 0.995 | 0.01981 | 0.001203 | 0.196954 |
| 15 | 1125.501 | 20 | 0.986416 | 0.986 | 0.15119 | 0.001433 | 0.001433 |
| 18 | 1467.160 | 22 | 0.994650 | 0.995 | 0.05894 | 0.001039 | 0.111462 |
| 24 | 2843.809 | 26 | 0.998292 | 0.985 | 0.07450 | 0.001259 | 0.092475 |

Gaps are maximum absolute differences. All 172 method rows matched with
nonzero axial force and moment. The governing comparison takes the higher
STAAD ratio per member, not whichever matches better. No missing results,
divergence warnings or final failures. All five automated suites passed.
Selected design JSON and STAAD inputs unchanged from the pre-correction
searches. Both 120-interval sweeps passed. Of 57 lighter single-step trials,
only the 1075.1 kg P12 passed internally; it failed four STAAD members
(1.007). P18 first trial failed internally on STAAD forces (1.002).
These are preliminary illustrative load sets, not project approval.

## Part A2 revalidation | 2026-12-13

Basis: [Table 2 and A2 controls](ENGINEERING_DECISIONS.md#part-a2-and-web-boundary-controls--2026-12-13--review-hold).
The plain `python is800.py` checks include the two biaxial load cases below.
Recreate in STAAD SPACE with two isolated 2 m vertical cantilevers, fixed
bases and ISMB500 (Indian), E=205000 MPa, fy=250, fu=410 MPa. At each tip,
FX 10 FY -100 FZ 1 kN. PERFORM ANALYSIS, CODE IS800 LSD, CMX 0.6, CMY and
CMZ 0.9, TRACK 2. Critical base P=100 kN, Mz=20 and My=2 kNm.

| KY=KZ | LX m | STAAD Mdz kNm | Hand (i)/(ii) | Recomputed with STAAD Mdy | STAAD (i)/(ii) | Headline |
|---:|---:|---:|---:|---:|---:|---:|
| 2 | 4 | 335.213 | .185/.116 | .180/.113 | .180/.113 | .633 |
| 1 | 2 | 434.375 | .129/.102 | .125/.100 | .125/.100 | .316 |

Hand minor capacity 51.89 kNm using the document's cantilever cap vs
59.091 in STAAD. The headline is slenderness. K=1 is a software control;
LX is an independent input. This verifies the equations, not a 3D analysis
capability for the 2D portal solver.

### Web class boundaries

44 additional first-order welded I cantilever tests in STAAD.Pro 2026.
At the fixed base: Mz=240 kNm, tw=8, bf=250, tf=16 mm, E=200000 MPa,
fy=345, fu=490 MPa. TAPERED, STP 2, MTH 2, LX=2 m. Repeat the following
force pairs for both constant depth and a 50 mm reduction at the tip:

| Clear d mm | Class transition | Design crossing kN | Nominal crossing kN | STAAD bracket kN |
|---:|---|---:|---:|---|
|560|Plastic to compact|30.22|33.24|33 to 34|
|643|Compact to semi-compact|120.53|132.58|132 to 133|
|720|Semi-compact to slender|413.78|455.16|455 to 456|
|800|Semi-compact to slender|163.91|180.30|180 to 181|

Signed nominal ratios with the appropriate Table 2 branches reproduced
all 44 printed web classes. The sizing model was more restrictive in 18
(17 compression cases and one tension case). It uses design stress and
does not increase class limits under tension. No nominal-stress override.
The axial-only Table 2 limit is checked separately for whole welded member
load cases without shear or bending, not at a single inflection point.
Pure compression with a Class 4 web is rejected, not sized by the combined
method. The station CSV records the combined web class, not the flange or
the overall section class.

Fresh P24/P18/P12/P15 searches after the A2 changes reproduced the preceding
table, including all four design JSON files and STAAD inputs byte for byte.
86/86 passed both external checks. All 172 matched rows had nonzero N and M.
82/86 governing web classes agreed. At P24 20002/20108 the design class was
compact vs plastic; at P18 20003/20105 uplift it was semi-compact vs compact.
All four disagreements were more restrictive internally. None warrants
removing a design check. All five local suites passed, including SHS web area.

## Limits

No global optimality or comprehensive code compliance claim. Verify interior extrema between
stations, actual restraint and taper modelling, second-order assumptions, wind coefficients,
load patterns, stability, connections and detailing before use. No live truss/crane or packaged
executable validation in this audit. Slender-web and tension-field exceptions and prismatic
double-angle exclusions remain internal checks, not independent STAAD approval. Positive
internal knee moment denotes inner-flange compression, not sagging. Qualified review required.

### 2026-12-20 Follow-up Audit (based on `codex/peb-calculation-audit`)

- `is800.py`: Floored IS 800:2007 Cl. 9.3.2.2 `Kz >= 1.0` when `lam_z < 0.2` across I-sections, tubes, and double angles (preventing unconservative `Kz < 1.0` for stocky members) and clamped `klt >= 0.0` for heavily overstressed axial compression.
- `demo_two_span.py`: Guarded `sys.argv[1]` output-directory override with `__name__ == "__main__"` so importing `demo_two_span` under `pytest -q` writes to `demo/` instead of `-q/` and no longer crashes `test_runner_plumbing.py`.
- Re-verified all 5 CI suites (`is800.py`, `test_model.py`, `test_optimiser.py`, `app.py --selftest`, `test_runner_plumbing.py`) plus `pytest -q`.

### 2026-12-21 Master QA Performance & GUI Hardening (`audit/optistruct-master-qa`)

- `banded.py`: Replaced unbuffered `np.add.at` scatter-assembly in `BandedSPD.band()` with C-vectorized `np.bincount(flat[keep], weights=values[keep], minlength=(u+1)*n)`. Measured benchmark (300-DOF banded matrix × 500 assemblies): `69.4 ms → 30.5 ms` (**2.28× faster**, `maxdiff = 0.00e+00`).
- `app.py`: Guarded `load()` against malformed JSON with explicit `messagebox.showerror` and prevented concurrent duplicate worker threads when clicking `Optimise` while a run is active.
- Re-verified all 5 CI suites (`is800.py`, `test_model.py`, `test_optimiser.py`, `app.py --selftest`, `test_runner_plumbing.py`).

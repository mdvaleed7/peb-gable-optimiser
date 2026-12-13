# Validation | 2026-12-13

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

## Limits

No global optimality or comprehensive code compliance claim. Verify interior extrema between
stations, actual restraint and taper modelling, second-order assumptions, wind coefficients,
load patterns, stability, connections and detailing before use. No live truss/crane or packaged
executable validation in this audit. Slender-web and tension-field exceptions and prismatic
double-angle exclusions remain internal checks, not independent STAAD approval. Positive
internal knee moment denotes inner-flange compression, not sagging. Qualified review required.

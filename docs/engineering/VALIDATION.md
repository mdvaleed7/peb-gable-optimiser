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

### Live STAAD.Pro 2026 cross-check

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

## Limits

No global optimality or comprehensive code compliance claim. Verify interior extrema between
stations, actual restraint and taper modelling, second-order assumptions, wind coefficients,
load patterns, stability, connections and detailing before use. No live truss/crane or packaged
executable validation in this audit. Slender-web and tension-field exceptions and prismatic
double-angle exclusions remain internal checks, not independent STAAD approval. Positive
internal knee moment denotes inner-flange compression, not sagging. Qualified review required.

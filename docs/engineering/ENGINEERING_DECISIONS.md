# Decisions | 2026-12-13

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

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

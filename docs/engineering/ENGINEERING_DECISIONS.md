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

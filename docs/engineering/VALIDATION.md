# Validation | 2026-12-13

`python test_model.py` passed. New check: two unit springs in series, left fixed. Unit tip and middle loads give displacement columns (1,2) and (1,1); K times the first restores (0,1). Existing pinned portal, L=20 m, h=6 m, nearly flat, equal EI, 10 kN/m: reference knee magnitude 277.778 kN m, FE 277.387 within 1%. Section properties, equilibrium and reversed members passed.

## Limits

Not checked: full optimiser suite, second-order instability, limit-state code provisions, executable packaging or live STAAD. Internal positive knee moment denotes inner-flange compression; do not compare raw signs with sagging-positive diagrams.

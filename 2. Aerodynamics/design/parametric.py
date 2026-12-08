"""
VTOL Aerodynamic Design
========================================
Propeller-driven VTOL — Fixed-wing cruise mode sizing.

By: Samuel Melendez

All SI units unless noted.
"""

import numpy as np
import pandas as pd
from itertools import product
from aero import wing
# ═══════════════════════════════════════════════════════════════════════════════
# 1. PARAMETERS FROM PRELIMINARY DESIGN
# ═══════════════════════════════════════════════════════════════════════════════

MTOW,S,P, V_stall, V_c, V_max, AR = wing()

# ═══════════════════════════════════════════════════════════════════════════════
# 2. PARAMETRIC STUDY DEFINITION (CRUISE STRUDY)
# ═══════════════════════════════════════════════════════════════════════════════

inf = 2
sup = 2
num = inf + sup + 1

AR_par     = np.linspace(AR - inf, AR + sup, num)
lambda_par = np.linspace(0.2, 1, 9)

# Generate all combinations
rows = []
for ar, lam in product(AR_par, lambda_par):
    b_val      = np.sqrt(ar * S)
    c_mean_val = S / b_val
    c_root     = 2 * S / (b_val * (1 + lam))
    c_tip      = lam * c_root
    rows.append({
        'case_id'     : len(rows) + 1,
        'AR'          : round(ar, 4),
        'taper_ratio' : round(lam, 4),
        'b_m'         : round(b_val, 4),
        'c_mean_m'    : round(c_mean_val, 4),
        'c_root_m'    : round(c_root, 4),
        'c_tip_m'     : round(c_tip, 4),
    })

df = pd.DataFrame(rows)
df.to_csv('parametric_cases.csv', index=False)
print(df)
print(f"\nTotal cases: {len(df)}")
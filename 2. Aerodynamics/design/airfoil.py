import numpy as np

from aero import wing, aero

print("\n── Running Airfoil Parameters Calculation ──────────────────────────────")

# ═══════════════════════════════════════════════════════════════════════════════
# 1. PARAMETERS FROM AERO OPERATIONS
# ═══════════════════════════════════════════════════════════════════════════════

MTOW,S,P, V_stall, V_c, V_max, AR = wing()
CL_c,CL_TO,CL_R,CL_max  = aero()

# ═══════════════════════════════════════════════════════════════════════════════
# 2. CALCULATE AIRFOIL PARAMETERS
# ═══════════════════════════════════════════════════════════════════════════════

CL_cw = CL_c/0.95         # Wing cruise coefficient
Cl_i = CL_cw/0.9          # Airfoil ideal lift coefficient
CL_maxw = CL_max/0.95     # Wing maximum lift coefficient
Cl_maxgross = CL_maxw/0.9 # Wing airfoil gross maximum lift coefficient

# ═══════════════════════════════════════════════════════════════════════════════
# 3. RESULTS
# ═══════════════════════════════════════════════════════════════════════════════

print("\n── Results ─────────────────────────────────────────────────────────")
print(f"Airfoil Parameters:")
print(f"  Wing cruise lift coefficient               : {CL_cw:.4f}")
print(f"  Airfoil ideal lift coefficient             : {Cl_i:.4f}")
print(f"  Wing maximum lift coefficient              : {CL_maxw:.4f}")
print(f"  Wing airfoil gross maximum lift coefficient: {Cl_maxgross:.4f}")
print("\n")
print("─────────────────────────────────────────────────────────────────────")
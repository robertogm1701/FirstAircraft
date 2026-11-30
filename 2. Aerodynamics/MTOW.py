"""
VTOL Maximum Take Off Weight Estimation
========================================
Propeller-driven VTOL — Fixed-wing cruise mode sizing.

By: Samuel Melendez

All SI units unless noted.
"""

import numpy as np
from preliminary import results

print("\n── Running MTOW Calculation ──────────────────────────────")

# ═══════════════════════════════════════════════════════════════════════════════
# 1. PARAMETERS
# ═══════════════════════════════════════════════════════════════════════════════

convergence = 0         #Initialize convergence as FALSE
n           = 0         #Initialize iteretions at 0

max_it      = 1000      #Max num of iterations [100~1000]
tolerance   = 0.1      #Tolerance for convergence [0.01~1]

WS,WP, V_stall, V_c, V_max=results()

t_flight    = 0.16           #Flight time [h]
R           = V_c*(t_flight*3600)       # Range   [m]
e_spec      = 200       #Battery specific energy [Wh/kg] [150~250]
eta_dis     = 0.8       #Usable fraction of battery capacity [0.8~0.85]
eta_motor   = 0.85      #Fraction of electrical power that becomes shaft power [0.85~0.92]
Ef          = 0.55      #Empty weight fraction [0.55~0.65]
g           = 9.81      #Gravity [m/s²]

m_estimated = 1.5       #Initial estimated weight [kg]
W_total     = m_estimated*g #Total initial weight [N]

W_payload   = 1*g     #Payload Weight [kg]

# ═══════════════════════════════════════════════════════════════════════════════
# 2. CALCULATION
# ═══════════════════════════════════════════════════════════════════════════════

while convergence == 0 and n<max_it:
    P = W_total/WP                              #Power [W]

    E=(P*t_flight)/(eta_dis*eta_motor)          #Energy required [Wh]
    W_battery = (E/e_spec)*g                    #Battery weight [N]

    W_empty= Ef*W_total                         #Empty weight [N]
    W_total_new = W_empty+W_payload+W_battery   #New total weight [N]
    n=n+1                                       #Increase iteration

    if abs(W_total_new-W_total) < tolerance:
        convergence = 1
        print(f"Iteration:                {n}")
        print(f"Estimated weight:         {W_total:.4f} N ({W_total/g:.4f} kg)")
        print(f"Estimated empty weight:   {W_empty:.4f} N ({W_empty/g:.4f} kg)")
        print(f"Estimated battery weight: {W_battery:.4f} N ({W_battery/g:.4f} kg)")
        print(f"Residual:                 {abs(W_total_new-W_total):.4f}")
        print("─────────────────────────────────────────────────────────────────────")
    else:
        res = abs(W_total_new-W_total)
        W_total=W_total_new
        print(f"Iteration:                {n}")
        print(f"Estimated weight:         {W_total:.4f} N ({W_total/g:.4f} kg)")
        print(f"Estimated empty weight:   {W_empty:.4f} N ({W_empty/g:.4f} kg)")
        print(f"Estimated battery weight: {W_battery:.4f} N ({W_battery/g:.4f} kg)")
        print(f"Residual:                 {res:.4f}")
        print("─────────────────────────────────────────────────────────────────────")

# ═══════════════════════════════════════════════════════════════════════════════
# 3. RESULTS
# ═══════════════════════════════════════════════════════════════════════════════
W = W_total   #MTWO [N]
MTOW = W/g    #Maximum Take-Off Weight [kg]

S= W/WS       #Wing Area [m²]
P = W/WP      #Power [W]

if convergence == 0:
    print("\n UNCONVERGED ")
else:
    print("\n── Results ─────────────────────────────────────────────────────────")
    print("\n")
    print(f"  Considering a range of    : {R:.2f}   m)")
    print(f"  And an endurange of       : {t_flight}   h)")
    print("\n")
    print(f"  Converged after           : {n}   iterations")
    print(f"  Maximum Take-Off Weight   : {W:.4f}  N    ({MTOW:.4f}  kg)")
    print(f"    Empty weight            : {W_empty:.4f}  N  ({W_empty/g:.4f}  kg)")
    print(f"    Battery weight          : {W_battery:.4f}  N    ({W_battery/g:.4f}  kg)")
    print(f"    Payload weight          : {W_payload:.4f}  N    ({W_payload/g:.4f}  kg)")
    print(f"  Design Wing Area (S)      : {S:.4f}  m²")
    print(f"  Design Power (P)          : {P:.4f}  W")
    print("\n")
    print("─────────────────────────────────────────────────────────────────────")

def p_design():
    return MTOW, S, P, V_stall, V_c, V_max
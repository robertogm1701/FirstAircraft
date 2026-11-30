"""
VTOL Aerodynamic Design
========================================
Propeller-driven VTOL — Fixed-wing cruise mode sizing.

By: Samuel Melendez

All SI units unless noted.
"""

import numpy as np
from MTOW import p_design

print("\n── Running Aerodynamic Design ──────────────────────────────")

# ═══════════════════════════════════════════════════════════════════════════════
# 1. PARAMETERS FROM PRELIMINARY DESIGN
# ═══════════════════════════════════════════════════════════════════════════════

MTOW,S,P, V_stall, V_c, V_max=p_design()

# ═══════════════════════════════════════════════════════════════════════════════
# 2. DESIGN PARAMETERS
# ═══════════════════════════════════════════════════════════════════════════════

# Atmosphere
g        = 9.81         # Gravity                      [m/s²]
R        = 287.05       # Specific gas constant (air)  [J/kg*K]
T_sl     = 288.15       # Sea-level temperature        [K]
rho_sl   = 1.225        # Sea-level air density        [kg/m³]
L        = 0.0065       # Lapse rate                   [K/m]
h        = 122          # Service ceiling              [m]
h_c      = 80           # Nominal cruise altitude      [m]
T_ceil   = T_sl - L*h   # Temperature at service ceiling [K]
T_c   = T_sl - L*h_c   # Temperature at service ceiling [K]
rho_ceil = rho_sl*(T_ceil/T_sl)**(g/(R*L)-1)  # Density at service ceiling  [kg/m³]
rho_c = rho_sl*(T_c/T_sl)**(g/(R*L)-1)  # Density at service ceiling  [kg/m³]
sigma    = rho_ceil/rho_sl # Relative density at ceiling
S_mu     = 110.4        # Sutherland constant (air)     [K]
mu_sl    = 1.789*10**(-5) # Dynamic viscosity at sea level [Pa*s]
mu_c     = mu_sl * (T_ceil/T_sl)**(3/2)*((T_sl+S_mu)/(T_c+S_mu)) # Dynamic viscosity at cruise [Pa*s]

# Configuration
AR = 7                  # Aspect Ratio
b = np.sqrt(AR*S)       # Wingspan for rectangular wing
c = S/b                 # Mean chord for rectangular wing

# Performance
V_TO     = 1.2*V_stall  # Takoff speed      (1.1~1.3 Vs) [m/s]
V_R      = 1.2*V_stall  # Speed at rotation (1.1~1.2 Vs) [m/s]
Re_TO    = rho_sl*V_TO*c/mu_sl # Reynolds number at Take-off
Re_c     = rho_c*V_c*c/mu_c
Re_max   = rho_sl*V_max*c/mu_sl

# ═══════════════════════════════════════════════════════════════════════════════
# 3. AERODYNAMIC COEFFICIENTS
# ═══════════════════════════════════════════════════════════════════════════════

CL_c = (2*MTOW*g)/(rho_c*V_c**2*S)
CL_TO = 0.85*(2*MTOW*g)/(rho_sl*V_TO**2*S)
CL_R = (2*MTOW*g)/(rho_sl*V_R**2*S)
CL_max = (2*MTOW*g)/(rho_sl*V_stall**2*S)

# ═══════════════════════════════════════════════════════════════════════════════
# 4. RESULTS
# ═══════════════════════════════════════════════════════════════════════════════

print("\n── Results ─────────────────────────────────────────────────────────")
print(f"Parameters:")
print(f"  Using AR of       : {AR}")
print(f"  Wingspan          : {b:.4f}  m")
print(f"  Chord             : {c:.4f}  m")
print(f"  Stall speed       : {V_stall:.2f} m/s")
print(f"  Max speed         : {V_max:.2f} m/s")
print(f"  Cruise speed      : {V_c:.2f} m/s")
print(f"  Take-Off speed    : {V_TO:.2f} m/s")
print("\n")
print(f"Reynolds number:")
print(f"  Operating Reynolds number (Take-Off speed)    : {Re_TO:.0f}")
print(f"  Operating Reynolds number (Cruise speed)      : {Re_c:.0f}")
print(f"  Operating Reynolds number (Max speed)         : {Re_max:.0f}")
print("\n")
print(f"Lift Coefficient:")
print(f"  Cruise lift coefficient   : {CL_c:.2f}")
print(f"  Take-Off lift coefficient : {CL_TO:.2f}")
print(f"  Rotation lift coefficient : {CL_R:.2f}")
print(f"  Max lift coefficient      : {CL_max:.2f}")
print("\n")
print("─────────────────────────────────────────────────────────────────────")

# ═══════════════════════════════════════════════════════════════════════════════
# 5. 3D Visualization
# ═══════════════════════════════════════════════════════════════════════════════
print(S)

def wing():
    return MTOW,S,P, V_stall, V_c, V_max, AR

def aero():
    return CL_c,CL_TO,CL_R,CL_max
import numpy as np
import matplotlib.pyplot as plt
import math
import ussa1976

from pathlib import Path
from numerical_integrators import numerical_integration_methods
from governing_equations import flat_earth_eom
from tools.interpolators import fastInterp1
from vehicles_models.sphere import spheres

# Initialization
BASE_DIR = Path(__file__).resolve().parent

## Atmospheric data
atmosphere = ussa1976.compute()

## Get essential gravity and atmospheric data
alt_m = atmosphere["z"].values
rho_kgpm3 = atmosphere["rho"].values
c_mps = atmosphere["cs"].values
g_mps2 = ussa1976.core.compute_gravity(alt_m)

## Atmosphere and gravity data
amod = {"alt_m" : alt_m,\
        "rho_kgpm3" : rho_kgpm3, \
        "c_mps" : c_mps, \
        "g_mps2" : g_mps2}

## Define vehicle
vmod = spheres.BowlingBall()

print(f"The analytical terminal velocity is {vmod['Vterm_mps']:.2f} m/s.")


## Initial Conditions
u0_b_mps = 0.001
v0_b_mps = 0
w0_b_mps = 0

p0_b_rps = 0
q0_b_rps = 0
r0_b_rps = 0

phi0_rad = 0*math.pi/180
theta0_rad = -90*math.pi/180
psi0_rad = 0*math.pi/180

px0_n_m = 0
py0_n_m = 0
pz0_n_m = -10000

## Initial Conditions Array
x0 = np.array([u0_b_mps, v0_b_mps, w0_b_mps, 
               p0_b_rps, q0_b_rps, r0_b_rps, 
               phi0_rad, theta0_rad, psi0_rad, 
               px0_n_m, py0_n_m, pz0_n_m])

## Initial Conditions Column Vector
x0 = x0.transpose(); nx0 = x0.size

## Conditions
t0_s = 0.0
tf_s = 185.0
h_s = 0.01

# Numerically Solve Governing Equations

## Preallocate Solution Array
t_s = np.arange(t0_s, tf_s+h_s,h_s); nt_s = t_s.size
x = np.zeros((nx0,nt_s))

## Assign Initial Condition
x[:,0] = x0;

## Forward Euler Integration
t_s, x = numerical_integration_methods.forward_euler(flat_earth_eom.flat_earth_eom,t_s,x,h_s,vmod,amod)

# Post Processing

## Airspeed
True_Airspeed_mps = np.zeros((nt_s,1))
for i, element in enumerate(t_s):
    True_Airspeed_mps[i,0] = math.sqrt(x[0,i]**2 + x[1,i]**2 + x[2,i]**2)

## Altitude, speed of sound, and air density
Altitude_m = np.zeros((nt_s,1))
Cs_mps = np.zeros((nt_s,1))
Rho_kgpm3 = np.zeros((nt_s,1))

for i, element in enumerate(t_s):
    Altitude_m[i,0] = -x[11,i]
    Cs_mps[i,0] = fastInterp1(amod['alt_m'], amod['c_mps'], Altitude_m[i,0])
    Rho_kgpm3[i,0] = fastInterp1(amod['alt_m'], amod['rho_kgpm3'], Altitude_m[i,0])

## Angle of Attack
Alpha_rad = np.zeros((nt_s,1))
for i, element in enumerate(t_s):
    if x[0,i] == 0 and x[2,i] == 0:
        w_over_u = 0
    else:
        w_over_u = x[2,i]/x[0,i]

    Alpha_rad[i,0] = math.atan(w_over_u)

## Angle of Sideslip
Beta_rad = np.zeros((nt_s,1))
for i, element in enumerate(t_s):
    if x[1,i] == 0 and True_Airspeed_mps[i,0] == 0:
        v_over_VT = 0
    else:
        v_over_VT = x[1,i]/True_Airspeed_mps[i,0]

    Beta_rad[i,0] = math.asin(v_over_VT)

## Mach number
Mach = np.zeros((nt_s,1))
for i, element in enumerate(t_s):
    Mach[i,0] = True_Airspeed_mps[i,0]/Cs_mps[i,0]

print(f"The numerical terminal velocity is {x[0,-1]:.2f} m/s.")

## Main Data
fig, axes = plt.subplots(3, 3, figsize = (10,6))
fig.set_facecolor('black')
fig.suptitle("Velocities and Angles", fontsize=14, color='white')

### Axial velocity u^b/CM/n
axes[0,0].plot(t_s,x[0,:], color='yellow')
axes[0,0].set_xlabel('Time [s]', color='white')
axes[0,0].set_ylabel('u [m/s]', color='white')
axes[0,0].grid(True)
axes[0,0].set_facecolor('black')
axes[0,0].tick_params(colors='white')

### y-axis velocity v^b/CM/n
axes[0,1].plot(t_s,x[1,:], color='yellow')
axes[0,1].set_xlabel('Time [s]', color='white')
axes[0,1].set_ylabel('v [m/s]', color='white')
axes[0,1].grid(True)
axes[0,1].set_facecolor('black')
axes[0,1].tick_params(colors='white')

### z-axis velocity w^b/CM/n
axes[0,2].plot(t_s,x[2,:], color='yellow')
axes[0,2].set_xlabel('Time [s]', color='white')
axes[0,2].set_ylabel('w [m/s]', color='white')
axes[0,2].grid(True)
axes[0,2].set_facecolor('black')
axes[0,2].tick_params(colors='white')

### Roll rate p^b_b/n
axes[1,0].plot(t_s,x[3,:], color='yellow')
axes[1,0].set_xlabel('Time [s]', color='white')
axes[1,0].set_ylabel('p [r/s]', color='white')
axes[1,0].grid(True)
axes[1,0].set_facecolor('black')
axes[1,0].tick_params(colors='white')

### Pitch rate q^b_b/n
axes[1,1].plot(t_s,x[4,:], color='yellow')
axes[1,1].set_xlabel('Time [s]', color='white')
axes[1,1].set_ylabel('q [r/s]', color='white')
axes[1,1].grid(True)
axes[1,1].set_facecolor('black')
axes[1,1].tick_params(colors='white')

### Yaw rate r^b_b/n
axes[1,2].plot(t_s,x[5,:], color='yellow')
axes[1,2].set_xlabel('Time [s]', color='white')
axes[1,2].set_ylabel('r [r/s]', color='white')
axes[1,2].grid(True)
axes[1,2].set_facecolor('black')
axes[1,2].tick_params(colors='white')

### Roll angle phi
axes[2,0].plot(t_s,x[6,:], color='yellow')
axes[2,0].set_xlabel('Time [s]', color='white')
axes[2,0].set_ylabel('Phi [rad]', color='white')
axes[2,0].grid(True)
axes[2,0].set_facecolor('black')
axes[2,0].tick_params(colors='white')

### Pitch angle theta
axes[2,1].plot(t_s,x[7,:], color='yellow')
axes[2,1].set_xlabel('Time [s]', color='white')
axes[2,1].set_ylabel('Theta [rad]', color='white')
axes[2,1].grid(True)
axes[2,1].set_facecolor('black')
axes[2,1].tick_params(colors='white')

### yaw rate psi
axes[2,2].plot(t_s,x[8,:], color='yellow')
axes[2,2].set_xlabel('Time [s]', color='white')
axes[2,2].set_ylabel('Psi [rad]', color='white')
axes[2,2].grid(True)
axes[2,2].set_facecolor('black')
axes[2,2].tick_params(colors='white')

## Environment
fig1, axes1 = plt.subplots(1, 2, figsize = (10,6))
fig1.set_facecolor('black')
fig1.suptitle("Environment", fontsize=14, color='white')

### Altitude
axes1[0].plot(t_s,Altitude_m, color='pink')
axes1[0].set_xlabel('Time [s]', color='white')
axes1[0].set_ylabel('Altitude [m]', color='white')
axes1[0].grid(True)
axes1[0].set_facecolor('black')
axes1[0].tick_params(colors='white')

### Density
axes1[1].plot(t_s,Rho_kgpm3, color='pink')
axes1[1].set_xlabel('Time [s]', color='white')
axes1[1].set_ylabel('Rho [kg/m3]', color='white')
axes1[1].grid(True)
axes1[1].set_facecolor('black')
axes1[1].tick_params(colors='white')

## Aerodynamic Data
fig2, axes2 = plt.subplots(1, 3, figsize = (10,6))
fig2.set_facecolor('black')
fig2.suptitle("Aero Data", fontsize=14, color='white')

### AoA
axes2[0].plot(t_s,Alpha_rad, color='green')
axes2[0].set_xlabel('Time [s]', color='white')
axes2[0].set_ylabel('Alpha (rad)', color='white')
axes2[0].grid(True)
axes2[0].set_facecolor('black')
axes2[0].tick_params(colors='white')

### Sideslip
axes2[1].plot(t_s,Beta_rad, color='green')
axes2[1].set_xlabel('Time [s]', color='white')
axes2[1].set_ylabel('Beta [rad])', color='white')
axes2[1].grid(True)
axes2[1].set_facecolor('black')
axes2[1].tick_params(colors='white')

### Mach
axes2[2].plot(t_s,Mach, color='green')
axes2[2].set_xlabel('Time [s]', color='white')
axes2[2].set_ylabel('Mach', color='white')
axes2[2].grid(True)
axes2[2].set_facecolor('black')
axes2[2].tick_params(colors='white')

plt.tight_layout()
#plt.savefig(BASE_DIR / "saved_figures/sphere_drop_test.png")
plt.show()
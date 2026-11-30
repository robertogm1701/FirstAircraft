import numpy as np
import matplotlib.pyplot as plt
import math

from pathlib import Path
from numerical_integrators import numerical_integration_methods
from governing_equations import flat_earth_eom

# Initialization
BASE_DIR = Path(__file__).resolve().parent

## Define vehicle (sphere for testing)
r_sphere_m = 0.08
m_sphere_kg = 5
J_sphere_kgm2 = 0.4*m_sphere_kg*r_sphere_m**2

## Aircraft model properties
amod = {"m_kg" : 5, \
        "Jxz_b_kgm2" : 0, \
        "Jx_b_kgm2" : J_sphere_kgm2, \
        "Jy_b_kgm2" : J_sphere_kgm2, \
        "Jz_b_kgm2" : J_sphere_kgm2}

## Initial Conditions
u0_b_mps = 0
v0_b_mps = 0
w0_b_mps = 0

p0_b_rps = 0
q0_b_rps = 0
r0_b_rps = 0

phi0_rad = 0*math.pi/180
theta0_rad = 0*math.pi/180
psi0_rad = 0*math.pi/180

px0_n_m = 0
py0_n_m = 0
pz0_n_m = 0

## Initial Conditions Array
x0 = np.array([u0_b_mps, v0_b_mps, w0_b_mps, 
               p0_b_rps, q0_b_rps, r0_b_rps, 
               phi0_rad, theta0_rad, psi0_rad, 
               px0_n_m, py0_n_m, py0_n_m])

## Initial Conditions Column Vector
x0 = x0.transpose(); nx0 = x0.size

## Conditions
t0_s = 0.0
tf_s = 10.0
h_s = 0.005

# Numerically Solve Governing Equations

## Preallocate Solution Array
t_s = np.arange(t0_s, tf_s+h_s,h_s); nt_s = t_s.size
x = np.zeros((nx0,nt_s))

## Assign Initial Condition
x[:,0] = x0;

## Forward Euler Integration
t_s, x = numerical_integration_methods.forward_euler(flat_earth_eom.flat_earth_eom,t_s,x,h_s,amod)

# Post Processing

## Plot Data
fig, axes = plt.subplots(2, 4, figsize = (10,6))
fig.set_facecolor('black')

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
axes[0,3].plot(t_s,x[3,:], color='yellow')
axes[0,3].set_xlabel('Time [s]', color='white')
axes[0,3].set_ylabel('p [r/s]', color='white')
axes[0,3].grid(True)
axes[0,3].set_facecolor('black')
axes[0,3].tick_params(colors='white')

### Pitch rate q^b_b/n
axes[1,0].plot(t_s,x[4,:], color='yellow')
axes[1,0].set_xlabel('Time [s]', color='white')
axes[1,0].set_ylabel('q [r/s]', color='white')
axes[1,0].grid(True)
axes[1,0].set_facecolor('black')
axes[1,0].tick_params(colors='white')

### Yaw rate r^b_b/n
axes[1,1].plot(t_s,x[5,:], color='yellow')
axes[1,1].set_xlabel('Time [s]', color='white')
axes[1,1].set_ylabel('r [r/s]', color='white')
axes[1,1].grid(True)
axes[1,1].set_facecolor('black')
axes[1,1].tick_params(colors='white')

### Roll angle phi
axes[1,2].plot(t_s,x[6,:], color='yellow')
axes[1,2].set_xlabel('Time [s]', color='white')
axes[1,2].set_ylabel('Phi [rad]', color='white')
axes[1,2].grid(True)
axes[1,2].set_facecolor('black')
axes[1,2].tick_params(colors='white')

### Pitch angle theta
axes[1,3].plot(t_s,x[7,:], color='yellow')
axes[1,3].set_xlabel('Time [s]', color='white')
axes[1,3].set_ylabel('Theta [rad]', color='white')
axes[1,3].grid(True)
axes[1,3].set_facecolor('black')
axes[1,3].tick_params(colors='white')

plt.tight_layout()
plt.savefig(BASE_DIR / "saved_figures/sphere_drop_test.png")
plt.show()
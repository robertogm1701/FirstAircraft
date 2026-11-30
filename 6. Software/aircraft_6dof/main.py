import numpy as np
from numerical_integrators import numerical_integration_methods
from governing_equations import flat_earth_eom

# Initialization

## Initial Conditions
u0_b_mps = []
v0_b_mps = []
w0_b_mps = []

p0_b_rps = []
q0_b_rps = []
r0_b_rps = []

phi0_rad = []
theta0_rad = []
psi0_rad = []

px0_n_m = []
py0_n_m = []
pz0_n_m = []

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
h_s = 0.01

# Numerically Solve Governing Equations

## Preallocate Solution Array
t_s = np.arange(t0_s, tf_s+h_s,h_s); nt_s = t_s.size
x = np.empty((nx0, nt_s), dtype = float)

## Assign Initial Condition
x[:,0] = x0;

## Forward Euler Integration
t_s, x = numerical_integration_methods.forward_euler(flat_earth_eom.flat_earth_eom,t_s,x,h_s)

## Post Processing

# Plot Data

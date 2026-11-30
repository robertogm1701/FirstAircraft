import math
import numpy as np
from tools.interpolators import fastInterp1

def flat_earth_eom(t,x,vmod,amod):
    # Preallocate left hand side of equations
    dx = np.empty((12,), dtype=float)

    # Assign state variables

    ## Velocity
    u_b_mps = x[0]
    v_b_mps = x[1]
    w_b_mps = x[2]

    ## Angular Velocity
    p_b_rps = x[3]
    q_b_rps = x[4]
    r_b_rps = x[5]

    ## Euler Angles
    phi_rad = x[6]
    theta_rad = x[7]
    psi_rad = x[8]

    ## Position in NED CS
    px_n_m = x[9]
    py_n_m = x[10]
    pz_n_m = x[11]

    # Compute trig operations on Euler angles
    c_phi = math.cos(phi_rad)
    c_theta = math.cos(theta_rad)
    c_psi = math.cos(phi_rad)

    s_phi = math.sin(phi_rad)
    s_theta = math.sin(theta_rad)
    s_psi = math.sin(psi_rad)

    t_theta = math.tan(theta_rad)

    # Mass
    m_kg = vmod["m_kg"]

    # Moments of Inertia
    Jxz_b_kgm2 = vmod["Jxz_b_kgm2"]
    Jx_b_kgm2 = vmod["Jx_b_kgm2"]
    Jy_b_kgm2 = vmod["Jy_b_kgm2"]
    Jz_b_kgm2 = vmod["Jz_b_kgm2"]

    # Current altitude
    h_m = -pz_n_m

    # US Standard Atmosphere 1976
    rho_interp_kgpm3 = fastInterp1(amod["alt_m"], amod["rho_kgpm3"], h_m)
    c_interp_mp2 = fastInterp1(amod["alt_m"], amod["c_mps"], h_m)

    # Air data calculation
    true_airspeed_mps = math.sqrt(u_b_mps**2 + v_b_mps**2 + w_b_mps**2)
    qbar_kgpms2 = 0.5*rho_interp_kgpm3*true_airspeed_mps**2

    if u_b_mps == 0 and w_b_mps == 0:
        w_over_u = 0
    else:
        w_over_u = w_b_mps/u_b_mps

    if true_airspeed_mps == 0 and v_b_mps == 0:
        v_over_VT = 0
    else:
        v_over_VT = v_b_mps/true_airspeed_mps

    alpha_rad = math.atan(w_over_u)
    beta_rad = math.sin(v_over_VT)

    s_alpha = math.sin(alpha_rad)
    c_alpha = math.cos(alpha_rad)

    s_beta = math.sin(beta_rad)
    c_beta = math.cos(beta_rad)

    # Gravity
    gz_interp_n_mps2 = fastInterp1(amod["alt_m"], amod['g_mps2'], h_m)

    # Gravity in BCS
    gx_b_mps2 = -s_theta * gz_interp_n_mps2
    gy_b_mps2 = s_phi*c_theta*gz_interp_n_mps2
    gz_b_mps2 = c_phi*c_theta*gz_interp_n_mps2

    # Aerodynamic Forces
    drag_kgmps2 = vmod["CD_approx"]*qbar_kgpms2*vmod["Aref_m2"]
    side_kgmps2 = 0
    lift_kgmps2 = 0

    # External forces
    Fx_b_kgmps2 = -(c_alpha*c_beta*drag_kgmps2 - c_alpha*s_beta*side_kgmps2 - s_alpha*lift_kgmps2)
    Fy_b_kgmps2 = -(s_beta*drag_kgmps2 + c_beta*side_kgmps2)
    Fz_b_kgmps2 = -(s_alpha*c_beta*drag_kgmps2 - s_alpha*s_beta*side_kgmps2 + c_alpha*lift_kgmps2)

    # External moments
    l_b_kgm2ps2 = 0
    m_b_kgm2ps2 = 0
    n_b_kgm2ps2 = 0

    # Translational Equations
    ## u
    dx[0] = (1/m_kg)*Fx_b_kgmps2 + gx_b_mps2 - w_b_mps*q_b_rps + v_b_mps*r_b_rps
    ## v
    dx[1] = (1/m_kg)*Fy_b_kgmps2 + gy_b_mps2 - u_b_mps*r_b_rps + w_b_mps*p_b_rps
    ## w
    dx[2] = (1/m_kg)*Fz_b_kgmps2 + gz_b_mps2 - v_b_mps*p_b_rps + u_b_mps*q_b_rps

    # Denominator for Rotational Equations
    den = Jx_b_kgm2*Jz_b_kgm2 - Jxz_b_kgm2**2

    #Rotational Equations
    ## p
    dx[3] = (Jxz_b_kgm2*(Jx_b_kgm2-Jy_b_kgm2+Jz_b_kgm2)*p_b_rps*q_b_rps -
             (Jz_b_kgm2*(Jz_b_kgm2-Jy_b_kgm2)+Jxz_b_kgm2**2)*q_b_rps*r_b_rps +
             Jz_b_kgm2*l_b_kgm2ps2 + Jxz_b_kgm2*n_b_kgm2ps2) / den
    ## q
    dx[4] = ((Jz_b_kgm2-Jx_b_kgm2)*r_b_rps*p_b_rps - 
             Jxz_b_kgm2*(p_b_rps**2-r_b_rps**2)+m_b_kgm2ps2) / Jy_b_kgm2
    ## r
    dx[5] = (-Jxz_b_kgm2*(Jx_b_kgm2-Jy_b_kgm2+Jz_b_kgm2)*q_b_rps*r_b_rps -
             (Jx_b_kgm2*(Jx_b_kgm2-Jy_b_kgm2)+Jxz_b_kgm2**2)*p_b_rps*q_b_rps +
             Jxz_b_kgm2*l_b_kgm2ps2 + Jx_b_kgm2*n_b_kgm2ps2) / den

    # Kinematic Equations
    ## phi
    dx[6] = p_b_rps + s_phi*t_theta*q_b_rps + c_phi*t_theta*r_b_rps
    ## theta
    dx[7] = c_phi*q_b_rps - s_phi*r_b_rps
    ## psi
    dx[8] = s_phi/c_theta*q_b_rps + c_phi/c_theta*r_b_rps

    # Position (Navigation) Equations
    dx[9] = c_theta*c_psi*u_b_mps + \
            (-c_phi*s_psi + s_phi*s_theta*c_psi)*v_b_mps + \
            (s_phi*s_psi + c_phi*s_theta*c_psi)*w_b_mps
    dx[10] = c_theta*s_psi*u_b_mps + \
            (c_phi*c_psi + s_phi*s_theta*s_psi)*v_b_mps + \
            (-s_phi*c_psi + c_phi*s_theta*s_psi)*w_b_mps
    dx[11] = -s_theta*u_b_mps + \
            s_phi*c_theta*v_b_mps + \
            c_phi*c_theta*w_b_mps

    return dx
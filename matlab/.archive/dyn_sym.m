clear, clc

%% Main
spherical_robot = core.SphericalRobot();
params = spherical_robot.Params;

%% State Variables
r_oSphr = sym('r_oSphr', [3, 1], 'real');
quat_sphr = sym('quat_sphr', [4, 1], 'real');
v_oSphr = sym('v_oSphr', [3, 1], 'real');
omega_sphr = sym('omega_sphr', [3, 1], 'real');

syms theta_lMtr theta_rMtr real
syms omega_lMtr omega_rMtr real
syms tau_lMotor tau_rMotor real
 

%% Dynamics Subroutine
dyn_fcn_subroutine



%% State-Space Equations
u_ss = [tau_lMotor; tau_rMotor];
f_ss = [v_oSphr;
        0.5*rotation.quat_vec2mat([0; omega_sphr])*quat_sphr;
        omega_lMtr;
        omega_rMtr;
        M_dyn\(- C_dyn - G_dyn)];
g_ss = [zeros(9, 2);
        M_dyn\(F_dyn)];

xdot_ss = f_ss + g_ss*u_ss;
F_cntc = G_dyn_con(4:6) + C_dyn_con(4:6) - F_dyn_con(4:6, :)*u_ss ...
    + A_eq_con(4:6, 4:11)*xdot_ss(end - 7:end, :);    

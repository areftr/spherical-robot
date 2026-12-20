% clear, clc

%% Main
omega = sym('omega_', [3, 1], 'real');
OMEGA = rotation.mat_from_dual(omega);

omega_r = sym('omega_r_', [3, 1], 'real');
OMEGA_r = rotation.mat_from_dual(omega_r);

omega_e = sym('omega_e_', [3, 1], 'real');
OMEGA_e = rotation.mat_from_dual(omega_e);

syms theta theta_r theta_e real
v = sym('v_', [3, 1], 'real'); 
assume(sum(v.*v) == 1); assumeAlso(v(:), 'real')
v_r = sym('v_r_', [3, 1], 'real'); 
assume(sum(v_r.*v_r) == 1); assumeAlso(v_r(:), 'real')
v_e = sym('v_e_', [3, 1], 'real'); assume(sum(v_e.*v_e) == 1)
assume(sum(v_e.*v_e) == 1); assumeAlso(v_e(:), 'real')

rod = @(theta, v) eye(3)*cos(theta) + sin(theta)*utils.T1_fun(v) + ...
    (1 - cos(theta))*v*v';
R = rod(theta, v);
R_r = rod(theta, v);
R_e = rod(theta, v);



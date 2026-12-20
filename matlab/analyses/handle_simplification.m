% clear, clc

%% Main

syms theta real
R_theta = rotation.Rx(theta);


r_cLhdc_rel_oLhdl_fLhdl = sym('r_oLhdc_rel_cLhdl_fLhdl', [3, 1], 'real');
r_oLhdc_rel_oSphr_fLpin = sym('r_oLhdc_rel_oSphr_fLpin', [3, 1], 'real');

r_oLhdc_rel_oSphr_fLhdl = R_theta'*r_oLhdc_rel_oSphr_fLpin;


I_p_fLhdl = sym('I_p_fLhdl', [1, 3], 'real');
I_d_fLhdl = sym('I_d_fLhdl', [1, 3], 'real');
I_fLhdl = rotation.cal_I_mat(I_p_fLhdl, I_d_fLhdl);

omega_s_fLpin = sym('omega_s_fLpin', [3, 1], 'real');
OMEGA_s_fLpin = rotation.mat_from_dual(omega_s_fLpin);
syms omega_lm real
omega_r_fLpin = [omega_lm; 0; 0];

alpha_s_fLpin = sym('omega_s_fLpin', [3, 1], 'real');
syms alpha_lm real
alpha_r_fLpin = [omega_lm; 0; 0];

% simplify(R_theta'*cross(omega_s_fLpin, omega_r_fLpin))


omega_s_fLhdl = R_theta'*omega_s_fLpin;
omega_r_fLhdl = R_theta'*omega_s_fLpin;

alpha_s_fLhdl = R_theta'*alpha_s_fLpin;
alpha_r_fLhdl = R_theta'*alpha_s_fLpin;




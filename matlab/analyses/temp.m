% clear, clc

%% Main

syms theta real
R_theta = rotation.Rx(theta);

I_prnc = sym('I_prnc', [1, 3], 'real');
I_prdc = sym('I_prdc', [1, 3], 'real');
I_mat = rotation.cal_I_mat(I_prnc, I_prdc);


% omega = sym('omega_', [3, 1], 'real');
% OMEGA = rotation.mat_from_dual(omega);

% simplify(OMEGA*I_mat*omega)

% x = sym('x_', [3, 1], 'real');

aa = simplify(R_theta*I_mat*R_theta');





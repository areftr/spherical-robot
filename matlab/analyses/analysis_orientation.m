clear, clc
syms t real

syms psi theta phi real
syms dpsi dtheta dphi real

R_psi = rotation.Rx(psi);
R_theta = rotation.Ry(theta);
R_phi = rotation.Rz(phi);

partial_R_psi = diff(R_psi, psi);
partial_R_theta = diff(R_theta, theta);
partial_R_phi = diff(R_phi, phi);

res_r_psi = simplify(partial_R_psi*R_psi.');
res_r_theta = simplify(partial_R_theta*R_theta.');
res_r_phi = simplify(partial_R_phi*R_phi.');

OMEGA = simplify(...
    + res_r_psi*dpsi ...
    + R_psi*res_r_theta*R_psi.'*dtheta...
    + R_psi*R_theta*res_r_phi*R_theta.'*R_psi.'*dphi);
omega = rotation.dual_from_mat(OMEGA);
A = zeros(3, 'sym');
dangle_array = [dpsi; dtheta; dphi];
for i = 1:3
    for j = 1:3
        A(i, j) = diff(omega(i), dangle_array(j));
    end
end


% clear, clc

%% Main

r = sym('r_', [3, 1], 'real');
r_mat = rotation.mat_from_dual(r);

r1 = sym('r1_', [3, 1], 'real');
r1_mat = rotation.mat_from_dual(r1);

r2 = sym('r2_', [3, 1], 'real');
r2_mat = rotation.mat_from_dual(r2);


omega = sym('omega_', [3, 1], 'real');
OMEGA = rotation.mat_from_dual(omega);
omega1 = sym('omega1_', [3, 1], 'real');
OMEGA1 = rotation.mat_from_dual(omega1);
omega2 = sym('omega2_', [3, 1], 'real');
OMEGA2 = rotation.mat_from_dual(omega2);

alpha = sym('alpha_', [3, 1], 'real');
ALPHA = rotation.mat_from_dual(omega);


T = sym('T', [3, 3], 'real');
T1 = sym('T1', [3, 3], 'real');
T2 = sym('T2', [3, 3], 'real');

I_prnc = sym('I_prnc', [1, 3], 'real');
I_prdc = sym('I_prdc', [1, 3], 'real');
I_mat = rotation.cal_I_mat(I_prnc, I_prdc);


%% This Two Line Should Be Used Later
simplify(cross(r1, cross(alpha, r2)) - (- r1_mat*r2_mat*alpha))
simplify((- r1_mat*r2_mat) - (sum(r1.*r2)*eye(3) - rotation.dyadic(r2, r1)))


simplify(OMEGA'*omega)
simplify(OMEGA*T*r - cross(omega, T*r))
simplify(OMEGA1*OMEGA2*r - cross(omega1, cross(omega2, r)))
simplify((OMEGA1*OMEGA2 - OMEGA2*OMEGA1) - rotation.mat_from_dual(cross(omega1, omega2)))



simplify(cross(r1, OMEGA1*OMEGA2*r2) - r1_mat*OMEGA1*OMEGA2*r2)

simplify(cross(r1, OMEGA*r2) - (-r1_mat*r2_mat*omega))


Id = r1_mat*r2_mat;
simplify(r1_mat*OMEGA1*r2_mat*omega2 - (-cross(r1, cross(omega1, cross(omega2, r2)))))
simplify(r1_mat*OMEGA1 - (OMEGA1*r1_mat + rotation.mat_from_dual(cross(r1, omega1))))
simplify((r1_mat*OMEGA1 - OMEGA1*r1_mat) - rotation.mat_from_dual(cross(r1, omega1)))

simplify(rotation.cal_I_shift(r1) - (-r1_mat*r1_mat))



simplify(T*(cross(omega1, omega2)) - (-OMEGA2*trace(T)*omega1 + OMEGA2*T'*omega1 - OMEGA1*T'*omega2))
simplify(T*(cross(omega1, omega2)) - (cross(omega1, omega2)*trace(T) + cross(omega2, T'*omega1) - cross(omega1, T'*omega2)))


simplify(T*(cross(r1, r2)) - (-r2_mat*trace(T)*r1 + r2_mat*T'*r1 - r1_mat*T'*r2))
simplify(T*(cross(r1, r2)) - (cross(r1, r2)*trace(T) + cross(r2, T'*r1) - cross(r1, T'*r2)))


simplify(rotation.dual_from_mat(T*OMEGA + OMEGA*T') -  (-T' + trace(T)*eye(3))*omega)


simplify(rotation.dual_from_mat(r1_mat*OMEGA + OMEGA*r1_mat') -  (-r1_mat' + trace(r1_mat)*eye(3))*omega)

simplify((r1_mat*OMEGA1 + OMEGA1*r1_mat')*r2 - cross(cross(r1, omega1), r2))

% r2 = r1;
% omega2 = omega1;


simplify((r1_mat*r2_mat - r2_mat*r1_mat) - rotation.mat_from_dual(cross(r1, r2)))




%%
simplify(cross(r1, OMEGA1*OMEGA2*r2) - cross(r1, cross(omega1, cross(omega2, r2))))

I_mat_dual = utils.T2_fun(r1, r2);
expss = simplify(cross(r1, cross(omega1, cross(omega2, r2))));
expss1 = simplify(cross(omega1, I_mat_dual*omega2));
expss2 = simplify(cross(cross(r1, omega1), cross(omega2, r2)));
simplify(expss - (expss1 + expss2))


I_mat_dual = utils.T2_fun(r1, r2);
simplify(cross(r2, OMEGA*OMEGA*r1) - OMEGA*I_mat_dual*omega  - dot(omega, omega)*cross(r1, r2))

I_mat_dual = utils.T2_fun(r, r);
simplify(cross(r, OMEGA*OMEGA*r) - OMEGA*I_mat_dual*omega)

%%
aa = simplify(OMEGA1*I_mat*omega2 + I_mat*cross(omega1, omega2));

bb = OMEGA2*I_mat*omega1 + trace(I_mat)*cross(omega1, omega2);

simplify(aa - bb)

%%
simplify(cross(r1, cross(alpha, r2)) - utils.T2_fun(r1, r2)*alpha)
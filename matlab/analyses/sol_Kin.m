clear, clc
R_XYZ_fun = rotation.R_from_seq('xyz');

%% Main
R1 = sym('R_1', [3, 3], 'real');

R2 = sym('R_2', [3, 3], 'real');
syms theta1 theta2 real
theta = [theta1; theta2];
aa = simplify(rotation.Rx(theta1)*R1*rotation.Rx(theta2)*[0; 0; -1]);

syms phi psi real
bb = R2*[cos(phi)*cos(psi);
    cos(phi)*sin(psi);
    sin(phi)];

sol = solve(aa == bb, [theta1; theta2]);




R_base1 = sym('R_base1', [3, 3], 'real');
R_base2 = sym('R_base2', [3, 3], 'real');

R_hndl2 = sym('R_hndl2', [3, 3], 'real');
syms omega1 omega2 real
omega = [omega1; omega2];
omega_sphr = sym('omega_sphr', [3, 1], 'real');

bbb = simplify(cross(omega_sphr + R_base1*[omega(1); 0; 0] + R_base2*[omega(2);0;0], R_hndl2*[0;0;-1]));

R_base1 = R_XYZ_fun( 0.*(pi/180), 0.*(pi/180), 0.*(pi/180));
R_base2 = R_XYZ_fun( 0.*(pi/180), 0.*(pi/180), 90*(pi/180));

ccc = simplify(R_base1*rotation.Rx(theta1)*R_base2*rotation.Rx(theta2)*[0; 0; -1]) 

aa = [-sin(theta2);
  sin(theta1 - theta2)/2 + sin(theta1 + theta2)/2;
- cos(theta1 - theta2)/2 - cos(theta1 + theta2)/2]

syms x1 x2 x3
sol = solve(aa == [x1; x2; x3], [theta1; theta2])

syms phi psi real

    r = [cos(phi)*cos(psi);
         cos(phi)*sin(psi);
         sin(phi)];
 
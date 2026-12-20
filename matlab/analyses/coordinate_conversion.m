syms t real positive


nDim_coor1 = 3;
nDim_coor2 = 2;

% syms phi(t) psi(t)
% coor = [phi(t); psi(t)];
% syms phidot(t) psidot(t)
% coordot = [phidot(t); psidot(t)];
% syms phiddot(t) psiddot(t)
% coorddot = [phiddot(t); psiddot(t)];
% 
% 
% r = [cos(phi(t))*cos(psi(t)); 
%      cos(phi(t))*sin(psi(t)); 
%      sin(phi(t))];


% syms theta1(t) theta2(t)
% coor = [theta1(t); theta2(t)];
% syms thetadot1(t) thetadot2(t)
% coordot = [thetadot1(t); thetadot2(t)];
% syms thetaddot1(t) thetaddot2(t)
% coorddot = [thetaddot1(t); thetaddot2(t)];
% 
% 
% r = [-sin(theta2(t)); 
%       cos(theta2(t))*sin(theta1(t)); 
%      -cos(theta1(t))*cos(theta2(t))];


syms  theta1(t) theta2(t)
coor = [theta1(t); theta2(t)];
syms  thetadot1(t) thetadot2(t)
coordot = [thetadot1(t); thetadot2(t)];
syms  thetaddot1(t) thetaddot2(t)
coorddot = [thetaddot1(t); thetaddot2(t)];

r = [-sin(theta2(t)); 
      cos(theta2(t))*sin(theta1(t)); 
     -cos(theta2(t))*cos(theta1(t))];





coordot_sub = zeros(nDim_coor2, 1, 'sym');
coorddot_sub = zeros(nDim_coor2, 1, 'sym');
for i = 1:nDim_coor2
    coordot_sub(i) = diff(coor(i), t);
    coorddot_sub(i) = diff(coordot(i), t);
end






rdot = diff(r, t);
rdot = subs(rdot, coordot_sub, coordot);

J = zeros(nDim_coor1, nDim_coor2, 'sym');

for i = 1:nDim_coor1
    for j = 1:nDim_coor2
        c_temp = fliplr(coeffs(rdot(i), coordot(j), 'All'));
        if length(c_temp) > 1
            J(i, j) = c_temp(2);
        end
    end
end

simplify(rdot - J*coordot)



rddot = diff(rdot, t);
rddot = subs(rddot, coordot_sub, coordot);
rddot = subs(rddot, coorddot_sub, coorddot);



Jdot = diff(J);
Jdot = subs(Jdot, coordot_sub, coordot);

simplify(Jdot*coordot + J*coorddot - rddot)

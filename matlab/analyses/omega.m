% clear, clc

%% Main
syms t real 
syms theta(t)
assume(theta(t), 'real')
R(t) = rotation.Rx(theta(t));
simplify(simplify(diff(R, t))*R(t)')

% params = spherical_robot.Params;
%params_sym

%% State Variables
r_oSphr = sym('r_oSphr', [3, 1], 'real');
quat_sphr = sym('quat_sphr', [4, 1], 'real');
v_oSphr = sym('v_oSphr', [3, 1], 'real');
omega_sphr = sym('omega_sphr', [3, 1], 'real');


syms lPin_theta_lMtr rPin_theta_rMtr real
syms lPin_omega_lMtr rPin_omega_rMtr real
syms lPin_tau_lMotor tau_rMotor real
lPin_omega_lHdl_rel_sphr = [lPin_theta_lMtr; 0; 0];
lPin_omega_rHdl_rel_sphr = [lPin_theta_rMtr; 0; 0];
 

%% Simplification

% R_lPin_rel_sphr = utils.sym.get_mtrx("R_lPin_rel_sphr");
% R_rPin_rel_sphr = utils.sym.get_mtrx("R_rPin_rel_sphr");
R_lPin_rel_sphr = eye(3);
R_rPin_rel_sphr = eye(3);

R_lHdl_rel_lPin = rotation.Rx(lPin_theta_lMtr);
R_lHdl_rel_sphr = R_lPin_rel_sphr*R_lHdl_rel_lPin;

R_rHdl_rel_rPin = rotation.Rx(rPin_theta_rMtr);
R_rHdl_rel_sphr = R_rPin_rel_sphr*R_rHdl_rel_rPin;


lHdl_r_cLHdl_rel_oLHdl = utils.sym.get_vctr("lHdl_r_cLHdl_rel_oLHdl");
rHdl_r_cRHdl_rel_oRHdl = utils.sym.get_vctr("rHdl_r_cRHdl_rel_oRHdl");
sphr_r_oLHdl_rel_oSphr = utils.sym.get_vctr("sphr_r_oLHdl_rel_oSphr");
sphr_r_oRHdl_rel_oSphr = utils.sym.get_vctr("sphr_r_oRHdl_rel_oSphr");

sphr_r_cLHdl_rel_oLHdl = R_lHdl_rel_sphr*lHdl_r_cLHdl_rel_oLHdl;
sphr_r_cRHdl_rel_oRHdl = R_rHdl_rel_sphr*rHdl_r_cRHdl_rel_oRHdl;

sphr_r_cLHdl_rel_oSphr = sphr_r_cLHdl_rel_oLHdl ...
                       + sphr_r_oLHdl_rel_oSphr;
sphr_r_cRHdl_rel_oSphr = sphr_r_cRHdl_rel_oRHdl ...
                       + sphr_r_oRHdl_rel_oSphr;   


%% Test
A_eq_lHdl = zeros(3, 9);
C_dyn_lHdl = zeros(3, 1);
G_dyn_lHdl = zeros(3, 1);
F_dyn_lHdl = zeros(3, 2);



lPin_r_oLHdl_rel_oSphr = R_lPin_rel_sphr'*sphr_r_oLHdl_rel_oSphr;
lPin_I_lHdl_cLHdl = R_lHdl_rel_lPin*lHdl_I_lHdl_cLHdl*R_lHdl_rel_lPin';
lPin_I_lHdl_oLHdl = R_lHdl_rel_lPin*lHdl_I_lHdl_oLHdl*R_lHdl_rel_lPin';

lPin_r_cLHdl_rel_oLHdl = R_lHdl_rel_lPin*lHdl_r_cLHdl_rel_oLHdl;
lPin_r_cLHdl_rel_oSphr = R_lPin_rel_sphr'*sphr_r_cLHdl_rel_oSphr;

lPin_omega_sphr = R_lPin_rel_sphr'*sphr_omega_sphr;
lPin_OMEGA_sphr = R_lPin_rel_sphr'*sphr_OMEGA_sphr*R_lPin_rel_sphr;

lPin_omega_lHdl =  R_lPin_rel_sphr'*sphr_omega_lHdl;
lPin_OMEGA_lHdl = R_lPin_rel_sphr'*sphr_OMEGA_lHdl*R_lPin_rel_sphr;
lPin_OMEGA_lHdl_sum = R_lPin_rel_sphr'*sphr_OMEGA_lHdl_sum*R_lPin_rel_sphr;
lPin_omega_lHdl_rel_sphr = R_lPin_rel_sphr'*sphr_omega_lHdl_rel_sphr;
lPin_OMEGA_lHdl_rel_sphr = R_lPin_rel_sphr'*sphr_OMEGA_lHdl_rel_sphr*R_lPin_rel_sphr;

       
C_dyn_lHdl(1:3, 1) = + lPin_I_lHdl_cLHdl*(cross(lPin_omega_sphr, lPin_omega_lHdl_rel_sphr)) ...
+ lPin_OMEGA_lHdl*lPin_I_lHdl_cLHdl*lPin_omega_lHdl ...    
    + mass_lHdl*cross(lPin_r_cLHdl_rel_oLHdl, lPin_OMEGA_sphr^2*lPin_r_cLHdl_rel_oSphr) ...
    + mass_lHdl*cross(lPin_r_cLHdl_rel_oLHdl, lPin_OMEGA_lHdl_sum*lPin_r_cLHdl_rel_oLHdl) ...
;

mixed_vec = mass_lHdl*utils.T2_fun(lPin_r_cLHdl_rel_oLHdl, lPin_r_oLHdl_rel_oSphr);
A_eq_lHdl(1:3, 1:3) = (mass_lHdl*utils.T1_fun(lPin_r_cLHdl_rel_oLHdl))*R_lPin';
A_eq_lHdl(1:3, 4:6) = lPin_I_lHdl_oLHdl*R_lPin' + ...
    (...
        + mixed_vec ...
        )*R_lPin';
A_eq_lHdl(1:3, 7:9) = lPin_I_lHdl_oLHdl;        


% C_dyn_lHdl(1:3, 1) = ...
%     + mass_lHdl*cross(lPin_r_cLHdl_rel_oLHdl, lPin_OMEGA_sphr*lPin_OMEGA_sphr*lPin_r_oLHdl_rel_oSphr) ...  
%     + (lPin_OMEGA_sphr)*lPin_I_lHdl_oLHdl*(lPin_omega_sphr )  ...
%     + (lPin_OMEGA_lHdl_rel_sphr)*lPin_I_lHdl_oLHdl*(lPin_omega_lHdl_rel_sphr)  ...    
%     + (lPin_OMEGA_sphr)*lPin_I_lHdl_oLHdl*(lPin_omega_lHdl_rel_sphr)  ...
%     + (lPin_OMEGA_lHdl_rel_sphr)*lPin_I_lHdl_oLHdl*(lPin_omega_sphr)  ...
%     + lPin_I_lHdl_oLHdl*cross(lPin_omega_sphr, lPin_omega_lHdl_rel_sphr) ...    
%     ;
C_dyn_lHdl(1:3, 1) = ...
    + mass_lHdl*cross(lPin_r_cLHdl_rel_oLHdl, lPin_OMEGA_sphr*lPin_OMEGA_sphr*lPin_r_oLHdl_rel_oSphr) ...  
    + (lPin_OMEGA_sphr)*lPin_I_lHdl_oLHdl*(lPin_omega_sphr )  ...
    + (lPin_OMEGA_lHdl_rel_sphr)*lPin_I_lHdl_oLHdl*(lPin_omega_lHdl_rel_sphr)  ...    
    + 2*(lPin_OMEGA_lHdl_rel_sphr)*lPin_I_lHdl_oLHdl*(lPin_omega_sphr)  ...
    + trace(lPin_I_lHdl_oLHdl)*cross(lPin_omega_sphr, lPin_omega_lHdl_rel_sphr) ...
    ;


G_dyn_lHdl(1:3, 1) = -cross(lPin_r_cLHdl_rel_oLHdl, R_lPin'*F_wght_on_lHdl);
F_dyn_lHdl(1, 1:2) = [1, 0];



%% Dynamics Subroutine
% dyn_fcn_subroutine


%% Functions












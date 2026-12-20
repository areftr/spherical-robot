function [...
        u_act, xdot_ctrl, ...
        z1, z2, s, ubar1, ubar1dot,...
        V, Vdot, z1dot, z2dot, sdot,...
        p_plnt_des,  v_plnt_des,  a_plnt_des,...
        linKin_cMech_rel_oSphr,     rotKin_cMech_rel_oSphr, ...
        linKin_cMech_rel_oSphr_des, rotKin_cMech_rel_oSphr_des, ...
        linKin_cPend_rel_oSphr,     rotKin_cPend_rel_oSphr, ...
        linKin_cPend_rel_oSphr_des, rotKin_cPend_rel_oSphr_des] = ...
            controller(t, x_plant, x_ctrl,  ...
                       p_trck_ref, v_trck_ref, a_trck_ref, ...
                       params, config, verbos)

% persistent last_exec_time
% % persistent last_time
% persistent last_u_act
% 
% if isempty(last_exec_time) || t == 0
%     last_exec_time = 0;
% end
% if isempty(last_exec_time) || t == 0
%     last_check_time = 0;
% end
% 
% if isempty(last_u_act)  || t == 0
%     last_u_act = zeros(2, 1);
% end
%% Dimension Parameters
plnt_nu = params.sys.plant.nu; % Number of inputs
plnt_np = params.sys.plant.np; % Number of position states of plant
plnt_nv = params.sys.plant.nv; % Number of velocity states of plant
ctrl_n = params.sys.ctrl.n; % Number of controller states
ctrl_nt = params.ctrl.nt; % Number of tracking positions
ctrl_ns = params.ctrl.ns; % Number of sliding mode surfaces


%% Assign default Outputs
u_act = ones(plnt_nu, 1)*sin(t);
xdot_ctrl = zeros(ctrl_n, 1);



z1 = zeros(ctrl_ns, 1);
z2 = zeros(ctrl_ns, 1);
s = zeros(ctrl_ns, 1);
ubar1 = zeros(ctrl_ns, 1);
ubar1dot = zeros(ctrl_ns, 1);

V = 0;
Vdot = 0;
z1dot = zeros(ctrl_ns, 1);
z2dot = zeros(ctrl_ns, 1);
sdot = zeros(ctrl_ns, 1);

p_plnt_des = zeros(plnt_np, 1);
v_plnt_des = zeros(plnt_nv, 1);
a_plnt_des = zeros(plnt_nv, 1);

linKin_cMech_rel_oSphr = zeros(3, 3);
rotKin_cMech_rel_oSphr = zeros(3, 3);
linKin_cMech_rel_oSphr_des = zeros(3, 3);
rotKin_cMech_rel_oSphr_des = zeros(3, 3);

linKin_cPend_rel_oSphr = zeros(3, 3);
rotKin_cPend_rel_oSphr = zeros(2, 3);
linKin_cPend_rel_oSphr_des = zeros(3, 3);
rotKin_cPend_rel_oSphr_des = zeros(2, 3);


if config.ctrl.is_active

%% Robot Parameters
nHndl = params.robot.nHndl;
nShndl = params.robot.nShndl;
nDhndl = params.robot.nDhndl;

%% Plant States
r_oSphr = x_plant(1:3, :);
quat_sphr = x_plant(4:7, :);
if norm(quat_sphr) < 2*eps
    quat_sphr(1) = 1;
end
quat_sphr = quat_sphr/norm(quat_sphr);
theta_hjnt = x_plant(7 + 1:7 + nHndl);

v_oSphr = x_plant(plnt_np + 1:plnt_np + 3, :);
omega_sphr = x_plant(plnt_np + 4:plnt_np + 6, :);
omega_hjnt = x_plant(plnt_np + 7:end, :);

R_sphr = rotation.quat2rotm(quat_sphr');


%% Control States
% sprim_integral_tar = x_ctrl(1:ctrl_ns, :);

%% COM Calculation
if config.ctrl.mode == core.enums.ControlMode.MechComTracker || ...
   config.ctrl.mode == core.enums.ControlMode.PendComTracker
A_cMech_oSphr = zeros(3, 3);
A_cMech_alpha_sphr = zeros(3, 3);
A_cMech_alpha_hjnt = zeros(3, nHndl);
B_cMech = zeros(3, 1);



mass_sphr = params.robot.sphr.mass;
r_cSphr_rel_oSphr = R_sphr*params.robot.sphr.r_c_rel_o;

r_cSphr = r_oSphr + r_cSphr_rel_oSphr;
v_cSphr = v_oSphr + cross(omega_sphr, r_cSphr_rel_oSphr);

A_cMech_oSphr = A_cMech_oSphr + mass_sphr*eye(3);
A_cMech_alpha_sphr = A_cMech_alpha_sphr - mass_sphr*utils.T1_fun(r_cSphr_rel_oSphr);
B_cMech = B_cMech + mass_sphr*cross(omega_sphr, cross(omega_sphr, r_cSphr_rel_oSphr));

mass_hndl_arr = zeros(1, nHndl);
r_cHndl_arr = zeros(3, nHndl);
v_cHndl_arr = zeros(3, nHndl);

for iShndl = 1:nShndl
    hndl = params.robot.hndl(iShndl);
    mass_hndl_arr(iShndl) = params.robot.hndl(iShndl).mass;

    R_base_rel_sphr = hndl.R_base_rel_prnt;
    R_base = R_sphr*R_base_rel_sphr;
    R_hndl_rel_base = rotation.Rx(theta_hjnt(iShndl));
    R_hndl_rel_sphr = R_base_rel_sphr*R_hndl_rel_base;
    R_hndl = R_sphr*R_hndl_rel_sphr;

    r_cHndl_rel_oHndl = R_hndl*hndl.r_c_rel_o;
    r_oHndl_rel_oSphr = R_sphr*hndl.r_o_rel_oPrnt_fPrnt;
    r_cHndl_rel_oSphr = r_cHndl_rel_oHndl + r_oHndl_rel_oSphr;
    r_cHndl = r_oSphr + r_cHndl_rel_oSphr;
    r_cHndl_arr(:, iShndl) = r_cHndl;

    omega_hndl_rel_base = [omega_hjnt(iShndl); 0; 0];
    omega_hndl = omega_sphr + R_base*omega_hndl_rel_base;

    v_oHndl_rel_oSphr = cross(omega_sphr, r_oHndl_rel_oSphr);
    v_cHndl_rel_oHndl = cross(omega_hndl, r_cHndl_rel_oHndl);
    v_cHndl = v_oSphr + v_oHndl_rel_oSphr + v_cHndl_rel_oHndl;
    v_cHndl_arr(:, iShndl) = v_cHndl;

    A_cMech_oSphr = A_cMech_oSphr + hndl.mass*eye(3);
    A_cMech_alpha_sphr = A_cMech_alpha_sphr - hndl.mass*utils.T1_fun(r_cHndl_rel_oSphr);
    A_cMech_alpha_hjnt(:, iShndl) = - hndl.mass*utils.T1_fun(r_cHndl_rel_oHndl)*R_base*[1;0;0];
    B_cMech = B_cMech + hndl.mass*(...
        + cross(omega_sphr, cross(omega_sphr, r_oHndl_rel_oSphr)) ...
                - utils.T1_fun(r_cHndl_rel_oHndl)*(...
                    + cross(omega_sphr, R_base*omega_hndl_rel_base)) ...
                + cross(omega_hndl, cross(omega_hndl, r_cHndl_rel_oHndl)) ...      
        );
end

for iDhndl = 1:nDhndl
    idx1 = nShndl + 2*iDhndl - 1;    
    idx2 = nShndl + 2*iDhndl;

    hndl1 = params.robot.hndl(idx1);
    hndl2 = params.robot.hndl(idx2);

    mass_hndl_arr(idx1) = hndl1.mass;
    mass_hndl_arr(idx2) = hndl2.mass;

    R_base1_rel_sphr = hndl1.R_base_rel_prnt;
    R_base1 = R_sphr*R_base1_rel_sphr;
    R_hndl1_rel_base1 = rotation.Rx(theta_hjnt(idx1));
    R_hndl1_rel_sphr = R_base1_rel_sphr*R_hndl1_rel_base1;
    R_hndl1 = R_sphr*R_hndl1_rel_sphr;
    R_base2_rel_hndl1 = hndl2.R_base_rel_prnt;
    R_base2 = R_hndl1*R_base2_rel_hndl1;
    R_hndl2_rel_base2 = rotation.Rx(theta_hjnt(idx2));
    R_hndl2 = R_base2*R_hndl2_rel_base2;

    r_cHndl2_rel_oHndl2_fHndl2 = hndl2.r_c_rel_o;
    r_oHndl2_rel_oHndl1_fHndl1 = hndl2.r_o_rel_oPrnt_fPrnt;
    r_cHndl2_rel_oHndl2 = R_hndl2*r_cHndl2_rel_oHndl2_fHndl2;
    r_oHndl2_rel_oHndl1 = R_hndl1*r_oHndl2_rel_oHndl1_fHndl1;

    r_cHndl1_rel_oHndl1 = R_hndl1*hndl1.r_c_rel_o;
    r_oHndl1_rel_oSphr = R_sphr*hndl1.r_o_rel_oPrnt_fPrnt;
    r_cHndl1_rel_oSphr = r_cHndl1_rel_oHndl1 + r_oHndl1_rel_oSphr;
    r_cHndl1 = r_cHndl1_rel_oSphr + r_oSphr;
    r_cHndl_arr(:, idx1) = r_cHndl1;

    r_cHndl2_rel_oHndl1 = r_oHndl2_rel_oHndl1 + r_cHndl2_rel_oHndl2;
    r_oHndl1_rel_oSphr_fSphr = hndl1.r_o_rel_oPrnt_fPrnt;
    r_oHndl1_rel_oSphr = R_sphr*r_oHndl1_rel_oSphr_fSphr;
    r_cHndl2_rel_oSphr = r_cHndl2_rel_oHndl1 + r_oHndl1_rel_oSphr;
    r_cHndl2 = r_cHndl2_rel_oSphr + r_oSphr;
    r_cHndl_arr(:, idx2) = r_cHndl2;

    omega_hndl1_rel_base1 = [omega_hjnt(idx1); 0; 0];
    omega_hndl2_rel_base2 = [omega_hjnt(idx2); 0; 0];
    omega_hndl1 = omega_sphr + R_base1*omega_hndl1_rel_base1;
    omega_hndl2 = omega_sphr + R_base1*omega_hndl1_rel_base1 ...
                             + R_base2*omega_hndl2_rel_base2;

    v_oHndl1_rel_oSphr = cross(omega_sphr, r_oHndl1_rel_oSphr);
    v_cHndl1_rel_oHndl1 = cross(omega_hndl1, r_cHndl1_rel_oHndl1);
    v_cHndl1 = v_oSphr + v_oHndl1_rel_oSphr + v_cHndl1_rel_oHndl1;
    v_cHndl_arr(:, idx1) = v_cHndl1;

    v_oHndl2_rel_oHndl1 = cross(omega_hndl1, r_oHndl2_rel_oHndl1);
    v_cHndl2_rel_oHndl2 = cross(omega_hndl2, r_cHndl2_rel_oHndl2);
    v_cHndl2_rel_oSphr = v_oHndl1_rel_oSphr  ...
        + v_oHndl2_rel_oHndl1 + v_cHndl2_rel_oHndl2;
    v_cHndl2 = v_oSphr + v_cHndl2_rel_oSphr;
    v_cHndl_arr(:, idx2) = v_cHndl2;


    A_cMech_oSphr = A_cMech_oSphr + hndl1.mass*eye(3);
    A_cMech_alpha_sphr = A_cMech_alpha_sphr - hndl1.mass*utils.T1_fun(r_cHndl1_rel_oSphr);
    A_cMech_alpha_hjnt(:, idx1) = - hndl1.mass*utils.T1_fun(r_cHndl1_rel_oHndl1)*R_base1*[1;0;0];
    B_cMech = B_cMech + hndl1.mass*(...
        + cross(omega_sphr, cross(omega_sphr, r_oHndl1_rel_oSphr)) ...
        - utils.T1_fun(r_cHndl1_rel_oHndl1)*(...
            + cross(omega_sphr, R_base1*omega_hndl1_rel_base1)) ...
        + cross(omega_hndl1, cross(omega_hndl1, r_cHndl1_rel_oHndl1)) ...        
        ...
        );

    A_cMech_oSphr = A_cMech_oSphr + hndl2.mass*eye(3);
    A_cMech_alpha_sphr = A_cMech_alpha_sphr - hndl2.mass*utils.T1_fun(r_cHndl2_rel_oSphr);
    A_cMech_alpha_hjnt(:, idx1) =  A_cMech_alpha_hjnt(:, idx1) - hndl2.mass*utils.T1_fun(r_cHndl2_rel_oHndl1)*R_base1*[1; 0; 0];
    A_cMech_alpha_hjnt(:, idx2) =  - hndl2.mass*utils.T1_fun(r_cHndl2_rel_oHndl2)*R_base2*[1; 0; 0];
    B_cMech = B_cMech + hndl2.mass*(...
        + cross(omega_sphr, cross(omega_sphr, r_oHndl1_rel_oSphr)) ...
        + cross(omega_hndl1, cross(omega_hndl1, r_oHndl2_rel_oHndl1)) ...
        + cross(omega_hndl2, cross(omega_hndl2, r_cHndl2_rel_oHndl2)) ...
        -utils.T1_fun(r_oHndl2_rel_oHndl1)*cross(omega_sphr, R_base1*omega_hndl1_rel_base1)...
        -utils.T1_fun(r_cHndl2_rel_oHndl2)*(...
                + cross(omega_sphr, R_base1*omega_hndl1_rel_base1) ...
                + cross(omega_sphr, R_base2*omega_hndl2_rel_base2) ...
                + cross(R_base1*omega_hndl1_rel_base1, R_base2*omega_hndl2_rel_base2) ...
                ) ...       
        );
end

mass_mech = mass_sphr + sum(mass_hndl_arr);
r_cMech = (mass_sphr*r_cSphr + r_cHndl_arr*mass_hndl_arr')/mass_mech;
v_cMech = (mass_sphr*v_cSphr + v_cHndl_arr*mass_hndl_arr')/mass_mech;
r_cMech_rel_oSphr = r_cMech - r_oSphr;
v_cMech_rel_oSphr = v_cMech - v_oSphr;
linKin_cMech_rel_oSphr(:, 1) = r_cMech_rel_oSphr;
linKin_cMech_rel_oSphr(:, 2) = v_cMech_rel_oSphr;

A_cMech_oSphr = A_cMech_oSphr/mass_mech;
A_cMech_alpha_sphr = A_cMech_alpha_sphr/mass_mech;
A_cMech_alpha_hjnt = A_cMech_alpha_hjnt/mass_mech;
B_cMech = B_cMech/mass_mech;
end



switch config.ctrl.mode
case core.enums.ControlMode.LinearInequality
    
    % % q1 = params.ctrl.q1;
    % % q2 = params.ctrl.q2;
    % % beta = params.ctrl.beta;
    % gamma = params.ctrl.gamma;
    % lambda = params.ctrl.lambda;
    % eta = params.ctrl.eta;
    % % k = params.ctrl.k;
    % % kb1 = params.ctrl.kb1;
    % % kb2 = params.ctrl.kb2;
    % % kc1 = params.ctrl.kc1;
    % % kc2 = params.ctrl.kc2;
    % 
    % p_trck = r_oSphr(1:2, 1);
    % v_trck = v_oSphr(1:2, 1);
    % 
    % z1 = p_trck - p_trck_ref(1:2, 1);
    % z2 = v_trck - v_trck_ref(1:2, 1);
    % 
    % s = lambda.*z1 + z2;
    % a_trck_req1 = a_trck_ref(1:2, 1) - lambda.*z2 - gamma.*s - eta.*sign(s);
    % 
    % 
    % [M_dyn,     C_dyn,     G_dyn,     F_dyn, ...
    %  M_dyn_min, C_dyn_min, G_dyn_min, F_dyn_min] = ...
    %     dyn_plant(x_plant, params, config);
    % 
    % prog_Aineq = zeros(5, 2);
    % prog_bineq = zeros(5, 1);
    % 
    % 
    % prog_Aeq = zeros(5, 2);
    % prog_beq = zeros(5, 1);
    % 
    % 
    % f_plnt = -M_dyn_min\(C_dyn_min + G_dyn_min);
    % g_plnt = M_dyn_min\(F_dyn_min);
    % 
    % 
    % sphr_rad = params.robot.sphr.rad;
    % alpha_trck_req = [-a_trck_req1(2)/sphr_rad; a_trck_req1(1)/sphr_rad];
    % if s(1) > 1e-3
    %     prog_Aineq(2, :) = g_plnt(2, :);
    %     prog_bineq(2) = alpha_trck_req(2) - f_plnt(2);        
    % elseif s(1) < -1e-3
    %     prog_Aineq(2, :) = -g_plnt(2, :);
    %     prog_bineq(2) = -(alpha_trck_req(2) - f_plnt(2));
    % else
    %     prog_Aineq(2, :) = 0;
    %     prog_bineq(2) = 0;
    % 
    %     prog_Aeq(2, :) = g_plnt(2, :);
    %     prog_beq(2, :) = alpha_trck_req(2) - f_plnt(2);
    % end
    % if s(2) > 1e-3
    %     prog_Aineq(1, :) = -g_plnt(1, :);
    %     prog_bineq(1) = -(alpha_trck_req(1) - f_plnt(1));       
    % elseif s(2) < -1e-3
    %     prog_Aineq(1, :) = g_plnt(1, :);
    %     prog_bineq(1) = alpha_trck_req(1) - f_plnt(1);
    % else
    %     prog_Aineq(1, :) = 0;
    %     prog_bineq(1) = 0;
    % 
    %     prog_Aeq(1, :) = g_plnt(1, :);
    %     prog_beq(1, :) = alpha_trck_req(1) - f_plnt(1);        
    % end
    % 
    % 
    % ctrl_nut = plnt_nv - ctrl_nt - 3;
    % idx_unt_arr = [3 + 3:plnt_nv];
    % unt_state_uplim = 5*ones(ctrl_nut, 1);
    % unt_state_lowlim = -5*ones(ctrl_nut, 1);
    % v_plnt_unt = x_plant(idx_unt_arr);
    % for iUntState = 1:ctrl_nut
    %     idx_plnt = idx_unt_arr(iUntState) - 3;
    %     if v_plnt_unt(iUntState) > unt_state_uplim(iUntState)
    %         prog_Aineq(idx_plnt, :) = g_plnt(idx_plnt, :);
    %         prog_bineq(idx_plnt) = v_plnt_unt(iUntState) - f_plnt(idx_plnt);
    %     elseif v_plnt_unt(iUntState) < unt_state_lowlim(iUntState)
    %         prog_Aineq(idx_plnt, :) = - g_plnt(idx_plnt, :);
    %         prog_bineq(idx_plnt) = - (v_plnt_unt(iUntState) - f_plnt(idx_plnt));
    %     else
    %         prog_Aineq(idx_plnt, :) = g_plnt(idx_plnt, :);
    %         prog_bineq(idx_plnt) = inf;
    %     end
    % end
    % 
    % lb = [-100; -100];
    % ub = [100; 100];
    % prog_H = ones(nHndl);
    % prog_f = zeros(nHndl, 1);
    % prog_opts = optimoptions(...
    %     "quadprog",Display="none", ...
    %     FunctionTolerance=1e-3, ...
    %     OptimalityTolerance=1e-3, ...
    %     MaxIterations=20, ...
    %     ConstraintTolerance=1e-3, ...
    %     StepTolerance=1e-3);
    % [u_test, ~, prog_exitflag] = quadprog(...
    %     prog_H, prog_f, prog_Aineq, prog_bineq, prog_Aeq, prog_beq, lb, ub, last_u_act, prog_opts);
    % 
    % 
    % ctrl_reset = false;
    % if  prog_exitflag < 0 || ~all(isfinite(u_test))
    %    lb = lb*2;
    %    ub = ub*2;
    %    prog_Aineq(3:end, 3:end) = 0;
    %    prog_bineq(3:end) = 0;
    %     [u_test, ~, prog_exitflag] = quadprog(...
    %         prog_H, prog_f, prog_Aineq, prog_bineq, prog_Aeq, prog_beq, lb, ub, last_u_act, prog_opts);
    % end
    % 
    % if prog_exitflag < 0  || ~all(isfinite(u_test))
    %     u_test = zeros(2, 1);
    %     ctrl_reset = true;
    %     if verbos
    %         fprintf('control reset in t=%f\n.', t);
    %     end
    % else
    %     if any(abs(prog_Aeq*u_test - prog_beq) > 1e-2 ) && verbos
    %         fprintf('Equality violationt=%f\n.', t);
    %     end        
    %     if any(prog_Aineq*u_test  - 1e-1 > prog_bineq) && verbos
    %         fprintf('Limit violation type1 t=%f\n.', t);
    %     end
    % end
    % 
    % ctrl_applied = false;
    % Vdot_tol = 1e-5;
    % if  t - last_exec_time > 1e-3
    %     last_exec_time = t;
    %     u_act = u_test;
    %     last_u_act = u_act;
    %     ctrl_applied = true;
    %     Vdot_tol = 1e-7;
    % else
    %     u_act = last_u_act;
    % end
    % 
    % a_plnt = M_dyn\(F_dyn*u_act - (C_dyn + G_dyn));
    % % a_plnt_eqvn = f_plnt + g_plnt*u_test;
    % % a_plnt_eqvn_err = xdot_plnt - xdot_plnt_eqvn;
    % % if norm(xdot_plnt_eqvn_err) > 1e-8
    % %     fprintf('Invalud error in dynamic equivalent equation in t=%f\n.', t);
    % % end
    % a_trck = a_plnt(1:2, :);
    % z2dot = a_trck - a_trck_ref(1:2, :);
    % sdot = lambda.*z2 + z2dot;
    % Vdot = sum(s.*sdot);
    % 
    % % if temp_step == 185
    % %     temp_check = 1;
    % % end
    % trigger_by_v = false;
    % if Vdot > Vdot_tol && ~ctrl_reset
    %     if ~ctrl_applied && t - last_exec_time > 5e-4
    %         last_exec_time = t;
    %         u_act = u_test;
    %         last_u_act = u_act;
    %         ctrl_applied = true;
    %         trigger_by_v = true;
    %     else
    %         if  verbos
    %             fprintf('Unstable controller t=%f\n.', t);
    %         end
    %     end
    % end
    % 
    % if ctrl_applied && ~ctrl_reset
    %     if trigger_by_v
    %         a_plnt = M_dyn\(F_dyn*u_act - (C_dyn + G_dyn));
    %         a_trck = a_plnt(1:2, :);
    % 
    % 
    %         z2dot = a_trck - a_trck_ref(1:2, :);
    %         sdot = lambda.*z2 + z2dot;
    %         Vdot = sum(s.*sdot);
    %         if Vdot > 0 && verbos
    %             fprintf('Unstable controller (after substitution) t=%f\n.', t);
    %         end            
    %     end
    % 
    %     alpha_trck = a_plnt(4:5, :);
    %     xdot_unt = a_plnt(idx_unt_arr, :);
    %     % eval_check = [xdot_unt > unt_state_lowlim, xdot_unt < unt_state_uplim];
    %     % if  any(~eval_check, 'all') && verbos
    %     %     fprintf('Limit violation type2 t=%f\n.', t);
    %     % end
    % 
    % 
    %     % a_trck_req_check = a_trck_ref(1:2, 1) - lambda.*z2 - gamma.*s -mu.*sign(s);
    %     % z2dot = a_trck - a_trck_ref(1:2, :);
    %     % sdot_check = - gamma.*s -mu.*sign(s);
    % 
    %     % d_ctrl(1) = a_trck_req1(1) - alpha_trck(2)*sphr_rad
    %     % d_ctrl(2) = a_trck_req1(2) + alpha_trck(1)*sphr_rad
    %     d_ctrl = a_trck_req1 - a_trck;
    %     mu = abs(d_ctrl);
    %     % if  any(sign(d_ctrl) ~= sign(s))
    %     %     fprintf('Invalid s sign in t=%f\n.', t);
    %     % end
    %     a_trck_req2 = -mu.*sign(s);
    %     a_trck_req = a_trck_req1 + a_trck_req2;
    %     a_trck_req_err = a_trck_req - a_trck;
    %     if norm(a_trck_req_err) > 1e-2 && verbos
    %         fprintf('Invalid control law construction in t=%f\n.', t);
    %     end
    % 
    %     Vdot_check = sum(-gamma.*s.^2 - (mu + eta).*abs(s));
    %     if norm(Vdot_check - Vdot) > 1e-2
    %         fprintf('Invalid lyapunov calculation in t=%f\n.', t);
    %     end
    % end
    % z1dot = z2;
    % V = 0.5*(s'*s);
    % % if Vdot > 1e-3
    % %     temp_val = 1;
    % % end
case core.enums.ControlMode.MechComTracker
    % % options = optimoptions('fsolve', 'Algorithm','levenberg-marquardt', 'Display','off');
    % % options = optimoptions('fsolve', 'Algorithm','levenberg-marquardt');
    % 
    % 
    % 
    % % Desired kinematics of COM (relative to origin) in helper frame
    % % A_temp = 45*pi/180;
    % % omega_temp = (2*pi)*0.1;
    % % phi_des = A_temp*cos(omega_temp*t);
    % % phidot_des = -A_temp*omega_temp*sin(omega_temp*t);
    % % phiddot_des = -A_temp*omega_temp^2*cos(omega_temp*t);
    % % 
    % % A_temp = 45*pi/180;
    % % omega_temp = (2*pi)*0.01;
    % % psi_des = A_temp*cos(omega_temp*t);
    % % psidot_des = - A_temp*omega_temp*sin(omega_temp);
    % % psiddot_des = - A_temp*omega_temp^2*cos(omega_temp*t);
    % 
    % rho_des = 0.1;
    % rhodot_des = 0;
    % rhoddot_des = 0;
    % 
    % phi_des = (45)*(pi/180);
    % phidot_des = 0;
    % phiddot_des = 0;
    % 
    % 
    % psi_des = (30)*(pi/180);
    % psidot_des = 0;
    % psiddot_des = 0;    
    % 
    % theta_cMech_rel_oSphr_des = [
    %   rho_des;
    %   phi_des;
    %   psi_des
    %   ];
    % 
    % omega_cMech_rel_oSphr_des = [
    %   rhodot_des;
    %   phidot_des;
    %   psidot_des
    %   ];  
    % 
    % alpha_cMech_rel_oSphr_des = [
    %   rhoddot_des;
    %   phiddot_des;
    %   psiddot_des
    %   ];
    % 
    % 
    % % Desired kinematics of COM (relative to origin)
    % r_cMech_rel_oSphr_des = conv_cmech_pos_forw(theta_cMech_rel_oSphr_des);
    % J_des = cal_cmech_jacob(theta_cMech_rel_oSphr_des);
    % v_cMech_rel_oSphr_des = J_des*omega_cMech_rel_oSphr_des;
    % Jdot = cal_cmech_jac_derivative(theta_cMech_rel_oSphr_des, omega_cMech_rel_oSphr_des);
    % a_cMech_rel_oSphr_des = Jdot*omega_cMech_rel_oSphr_des + J_des*alpha_cMech_rel_oSphr_des;
    % 
    % % Actual kinematics of COM (relative to origin) in helper frame
    % theta_cMech_rel_oSphr = conv_cmech_pos_backw(r_cMech_rel_oSphr);
    % r_check = conv_cmech_pos_forw(theta_cMech_rel_oSphr);
    % if norm(r_check - r_cMech_rel_oSphr) > 1e-8
    %     fprintf("t = %f, Invalid error in com position conversion\n", t)
    % end
    % 
    % J = cal_cmech_jacob(theta_cMech_rel_oSphr);
    % omega_cMech_rel_oSphr = J\v_cMech_rel_oSphr;
    % v_check = J*omega_cMech_rel_oSphr;
    % if norm(v_check - v_cMech_rel_oSphr) > 1e-8
    %     fprintf("t = %f, Invalid error in com velocity conversion\n", t)
    % end    
    % 
    % 
    % 
    % [ M_dyn, C_dyn, G_dyn, F_dyn] = dyn_plant(x_plant, params, config);
    % % v_state = x_plant(np + 1:end);
    % H_dyn = C_dyn + G_dyn;
    % % 
    % % f = M_dyn^-1*(-H_dyn);
    % % c = M_dyn^-1*(-F_dyn); 
    % % 
    % % aa = 1;
    % % % M_aug = zeros(nv + 3, nv + 3);
    % % % B_aug = zeros(nv + 3, 1);
    % % % 
    % % % M_aug(1:nv, 1:nv) = M_dyn;
    % % % M_aug(7:8, 9:10) = -F_dyn(7:8, :);
    % % % M_aug(9:11, 1:3) = A_oSphr;
    % % % M_aug(9:11, 4:6) = A_alpha_sphr*R_sphr;
    % % % M_aug(9:11, 7:8) = A_alpha_hjnt;
    % % % M_aug(9:11, 11) = J(:, 1);
    % % % 
    % % % bb = Jdot*omega_cMech_rel_oSphr_des + B_acc;
    % % % aa = Jdot*omega_cMech_rel_oSphr_des + J*alpha_cMech_rel_oSphr_des;
    % % % 
    % % % B_aug(1:8, :) = -H_dyn;
    % % % B_aug(9:11, :) = bb - J(:, 2:3)*alpha_cMech_rel_oSphr_des(2:3, 1);
    % % % 
    % xdot_plnt = M_dyn\(F_dyn*u_act - H_dyn);
    % 
    % 
    % a_oSphr = xdot_plnt(1:3, :);
    % % alpha_sphr_fSphr = xdot_test(4:6, :);
    % % alpha_sphr = R_sphr*alpha_sphr_fSphr;
    % alpha_sphr = xdot_plnt(4:6, :);
    % alpha_hjnt = xdot_plnt(7:end, :);
    % 
    % 
    % a_cMech = A_cMech_oSphr*a_oSphr + A_cMech_alpha_sphr*alpha_sphr + A_cMech_alpha_hjnt*alpha_hjnt + B_cMech;
    % a_cMech_rel_oSphr = a_cMech - a_oSphr;
    % 
    % 
    % Jdot = cal_cmech_jac_derivative(theta_cMech_rel_oSphr, omega_cMech_rel_oSphr);
    % alpha_cMech_rel_oSphr = J\(a_cMech_rel_oSphr - Jdot*omega_cMech_rel_oSphr);
    % a_check = Jdot*omega_cMech_rel_oSphr + J*alpha_cMech_rel_oSphr;
    % if norm(a_check - a_cMech_rel_oSphr) > 1e-8
    %     fprintf("t = %f, Invalid error in com acceleration conversion\n", t)
    % end
    % 
    % linKin_cMech_rel_oSphr_des(:, 1) = r_cMech_rel_oSphr_des;
    % linKin_cMech_rel_oSphr_des(:, 2) = v_cMech_rel_oSphr_des;
    % linKin_cMech_rel_oSphr_des(:, 3) = a_cMech_rel_oSphr_des;
    % 
    % rotKin_cMech_rel_oSphr_des(:, 1) = theta_cMech_rel_oSphr_des;
    % rotKin_cMech_rel_oSphr_des(:, 2) = omega_cMech_rel_oSphr_des;
    % rotKin_cMech_rel_oSphr_des(:, 3) = alpha_cMech_rel_oSphr_des;
    % 
    % rotKin_cMech_rel_oSphr(:, 1) = theta_cMech_rel_oSphr;
    % rotKin_cMech_rel_oSphr(:, 2) = omega_cMech_rel_oSphr;
    % rotKin_cMech_rel_oSphr(:, 3) = alpha_cMech_rel_oSphr;
    % 
    % linKin_cMech_rel_oSphr(:, 3) = a_cMech_rel_oSphr;

case core.enums.ControlMode.PendComTracker


   %  % fsolve_opts = optimoptions('fsolve', 'Algorithm','levenberg-marquardt', 'Display','off');
   %  % fsolve_opts = optimoptions('fsolve', 'Algorithm','levenberg-marquardt');
   % 
   %  l_pend = -params.robot.hndl(2).r_c_rel_o(3);
   % 
   % 
   %  % Actual kinematics of COM (relative to origin)
   %  r_cPend_rel_oSphr = r_cHndl_arr(:, 2) - r_oSphr;
   %  v_cPend_rel_oSphr = v_cHndl_arr(:, 2) - v_oSphr;
   % 
   %  % Actual kinematics of COM (relative to origin) in helper frame
   %  theta_cPend_rel_oSphr = conv_cpend_pos_backw(r_cPend_rel_oSphr);
   %  r_check = conv_cpend_pos_forw(theta_cPend_rel_oSphr)*l_pend;
   %  if norm(r_check - r_cPend_rel_oSphr) > 1e-8
   %      fprintf("t = %f, Invalid error in com position conversion\n", t)
   %  end
   % 
   %  J_pend = cal_cpend_jacob(theta_cPend_rel_oSphr)*l_pend;
   %  omega_cPend_rel_oSphr = J_pend\v_cPend_rel_oSphr;
   %  v_check = J_pend*omega_cPend_rel_oSphr;
   %  if norm(v_check - v_cPend_rel_oSphr) > 1e-8
   %      fprintf("t = %f, Invalid error in com velocity conversion\n", t)
   %  end
   % 
   %  % Desired kinematics of COM (relative to origin) in helper frame
   %  % A_temp = 45*pi/180;
   %  % omega_temp = (2*pi)*0.1;
   %  % phi_des = A_temp*cos(omega_temp*t);
   %  % phidot_des = -A_temp*omega_temp*sin(omega_temp*t);
   %  % phiddot_des = -A_temp*omega_temp^2*cos(omega_temp*t);
   %  % 
   %  A_temp = 45*pi/180;
   %  omega_temp = (2*pi)*0.01;
   %  psi_des = A_temp*sin(omega_temp*t);
   %  psidot_des =  A_temp*omega_temp*cos(omega_temp);
   %  psiddot_des = - A_temp*omega_temp^2*sin(omega_temp*t);
   % 
   %  phi_des = (50)*(pi/180);
   %  phidot_des = 0;
   %  phiddot_des = 0;
   % 
   %  % psi_des = (0)*(pi/180);
   %  % psidot_des = 0.;
   %  % psiddot_des = 0;    
   % 
   %  theta_cPend_rel_oSphr_des = [
   %    phi_des;
   %    psi_des
   %    ];
   % 
   %  omega_cPend_rel_oSphr_des = [
   %    phidot_des;
   %    psidot_des
   %    ];  
   % 
   %  alpha_cPend_rel_oSphr_des = [
   %    phiddot_des;
   %    psiddot_des
   %    ];
   % 
   %  % Desired kinematics of COM (relative to origin)
   %  r_cPend_rel_oSphr_des = conv_cpend_pos_forw(theta_cPend_rel_oSphr_des)*l_pend;
   %  v_cPend_rel_oSphr_des = J_pend*omega_cPend_rel_oSphr_des;
   % 
   % 
   % 
   %  % Desired kinematics of handle joints
   %  theta_hjnt_des = conv_cpend_pos_backw(R_sphr'*r_cPend_rel_oSphr_des);
   %  check_theta_hjnt_des = R_sphr*R_base1_rel_sphr*rotation.Rx(theta_hjnt_des(1))...
   %              *R_base2_rel_hndl1*rotation.Rx(theta_hjnt_des(2))*[0;0;-l_pend] - r_cPend_rel_oSphr_des;
   %  if norm(check_theta_hjnt_des) > 1e-5
   %      fprintf("t = %f, Invalid error in check_theta_hjnt_des.\n", t)
   %  end
   % 
   % 
   % J_hjnt = cal_cpend_jacob(theta_hjnt)*l_pend;
   % B = - R_sphr'*cross(omega_sphr, r_cPend_rel_oSphr) + R_sphr'*J_pend*omega_cPend_rel_oSphr_des;
   % omega_hjnt_des = J_hjnt\B;
   % 
   %  check_omega_hjnt_des = norm(cross(omega_sphr + R_base1*[omega_hjnt_des(1); 0; 0] + R_base2*[omega_hjnt_des(2);0;0],r_cPend_rel_oSphr) - J_pend*omega_cPend_rel_oSphr_des);
   %  if norm(check_omega_hjnt_des) > 1e-5
   %      fprintf("t = %f, Invalid error in check_omega_hjnt_des.\n", t)
   %  end   
   % 
   % 
   %  % [ M_dyn, C_dyn, G_dyn, F_dyn] = dyn_plant(x_plant, params, config);
   %  % M_inv = M_dyn^(-1);
   %  % 
   %  % aa1 = cross(omega_sphr, R_base1*omega_hndl1_rel_base1) ...
   %  %     + cross(omega_sphr, R_base2*omega_hndl2_rel_base2) ...
   %  %     + cross(R_base1*omega_hndl1_rel_base1, R_base2_rel_base1*omega_hndl2_rel_base2);
   %  % H_dyn = C_dyn + G_dyn;
   %  % 
   %  % u_des_fcn = @(u) norm( ...
   %  %     cross(R_sphr*M_inv(4:6, :)*(F_dyn*u - H_dyn) + R_base1*[M_inv(7, :)*(F_dyn*u - H_dyn); 0; 0] + ...
   %  %           R_base2*[M_inv(8, :)*(F_dyn*u - H_dyn); 0; 0] + aa1, R_hndl2*[0;0;-ll]) + ...
   %  %     cross(omega_hndl2, cross(omega_hndl2, R_hndl2*[0; 0; -ll]))- a_cPend_rel_oSphr_des);
   %  % [sol_u_des, res_u_des] = fsolve(u_des_fcn, [0; 0], options);
   %  % if norm(res_u_des) > 1e-3 && verbose
   %  %     % fprintf("t = %f, Invalid error in u solution\n", t)
   %  % end
   % 
   % 
   % 
   % 
   %  [ M_dyn, C_dyn, G_dyn, F_dyn] = dyn_plant(x_plant, params, config);
   %  H_dyn = C_dyn + G_dyn;
   % 
   % 
   %  e1 = theta_cPend_rel_oSphr - theta_cPend_rel_oSphr_des;
   %  e2 = omega_cPend_rel_oSphr - omega_cPend_rel_oSphr_des;
   % 
   %  lambda1 = 2;
   %  s = e2 + lambda1*e1;
   %  k1 = 5;
   %  s = s*0;
   % 
   %  alpha_cPend_rel_oSphr_des = alpha_cPend_rel_oSphr_des - k1*s;
   % 
   %  Jdot_pend = cal_cpend_jac_derivative(theta_cPend_rel_oSphr, omega_cPend_rel_oSphr)*l_pend;
   %  a_cPend_rel_oSphr_des = Jdot_pend*omega_cPend_rel_oSphr + J_pend*alpha_cPend_rel_oSphr_des;
   % 
   % 
   % 
   %  % J_hjnt = cal_cpend_jacob(theta_hjnt)*l_pend;
   %  % Jdot_hjnt = cal_cpend_jac_derivative(theta_hjnt, omega_hjnt)*l_pend;
   % 
   % 
   % 
   %  % B11 = - R_sphr'*cross(omega_sphr, - cross(omega_sphr, r_cPend_rel_oSphr) + J_pend*omega_cPend_rel_oSphr) ...
   %  %       + R_sphr'*( - cross(omega_sphr, v_cPend_rel_oSphr) + a_cPend_rel_oSphr_des);
   %  % 
   %  % BB1 =  J_hjnt\B11  - J_hjnt\ Jdot_hjnt*omega_hjnt;
   %  % BB2 = J_hjnt\R_sphr'*utils.T1_fun(r_cPend_rel_oSphr);
   %  % 
   %  % % M_sub = M_dyn(1:8, 1:5);
   %  % % H_sub = H_dyn;
   %  % 
   %  % M_sub = [M_dyn(:, 1:3), M_dyn(:, 4:6) + M_dyn(:, 7:8)*BB2];
   %  % H_sub = H_dyn + M_dyn(:, 7:8)*BB1;
   %  % % M11 = M_sub(1:5, 1:5);
   %  % % M12 = M_sub(1:5, 6:7);
   %  % % M21 = M_sub(6:7, 1:5);
   %  % % M22 = M_sub(6:7, 1:5);
   %  % 
   %  % a1 = M_sub(1:5, :)\(- H_sub(1:5, :));
   %  % u_eq = F_dyn(6:8, :)\(M_sub(6:8, :)*a1 + H_sub(6:8, :));
   % 
   % 
   % 
   % 
   %  % 
   %  % % u_act = [-0.5; 0.1]*0;
   %  % u_act = u_eq;
   %  xdot_plnt = M_dyn\(F_dyn*u_act - H_dyn);
   % 
   %  % a_oSphr = xdot_test(1:3, :);
   %  alpha_sphr = xdot_plnt(4:6, :);
   %  alpha_hjnt = xdot_plnt(7:end, :);
   % 
   % 
   %  % Actual acceleration of COM (relative to origin)
   %  A_cPend_alpha_sphr = - utils.T1_fun(r_cHndl2_rel_oSphr);
   %  A_cPend_alpha_hjnt = zeros(3, nHndl);
   %  A_cPend_alpha_hjnt(:, 1) = -utils.T1_fun(r_cHndl2_rel_oHndl1)*R_base1*[1; 0; 0];
   %  A_cPend_alpha_hjnt(:, 2) = - utils.T1_fun(r_cHndl2_rel_oHndl2)*R_base2*[1; 0; 0];
   %  B_cPend = ...
   %      + cross(omega_sphr, cross(omega_sphr, r_oHndl1_rel_oSphr)) ...
   %      + cross(omega_hndl1, cross(omega_hndl1, r_oHndl2_rel_oHndl1)) ...
   %      + cross(omega_hndl2, cross(omega_hndl2, r_cHndl2_rel_oHndl2)) ...
   %      -utils.T1_fun(r_oHndl2_rel_oHndl1)*cross(omega_sphr, R_base1*omega_hndl1_rel_base1)...
   %      -utils.T1_fun(r_cHndl2_rel_oHndl2)*(...
   %              + cross(omega_sphr, R_base1*omega_hndl1_rel_base1) ...
   %              + cross(omega_sphr, R_base2*omega_hndl2_rel_base2) ...
   %              + cross(R_base1*omega_hndl1_rel_base1, R_base2*omega_hndl2_rel_base2) ...
   %              );
   %  a_cPend_rel_oSphr = A_cPend_alpha_sphr*alpha_sphr ...
   %      + A_cPend_alpha_hjnt*alpha_hjnt ...
   %      + B_cPend;
   %  % 
   %  % % Desired acceleration of handle joints (relative to origin)
   %  % J_hjnt = cal_cpend_jacob(theta_hjnt)*l_pend;
   %  % Jdot_hjnt = cal_cpend_jac_derivative(theta_hjnt, omega_hjnt)*l_pend;
   %  % 
   %  % B = - R_sphr'*cross(omega_sphr, - cross(omega_sphr, r_cPend_rel_oSphr) + J_pend*omega_cPend_rel_oSphr) ...
   %  %     + R_sphr'*( ...
   %  %          - cross(alpha_sphr, r_cPend_rel_oSphr) ...
   %  %          - cross(omega_sphr, v_cPend_rel_oSphr) ...
   %  %           + a_cPend_rel_oSphr_des) ;
   %  % 
   %  % 
   %  % B11 = - R_sphr'*cross(omega_sphr, - cross(omega_sphr, r_cPend_rel_oSphr) + J_pend*omega_cPend_rel_oSphr) ...
   %  %       + R_sphr'*( - cross(omega_sphr, v_cPend_rel_oSphr) + a_cPend_rel_oSphr_des);
   %  % B12 = R_sphr'*utils.T1_fun(r_cPend_rel_oSphr)*alpha_sphr;
   %  % alpha_hjnt_des = J_hjnt\(B - Jdot_hjnt*omega_hjnt);
   %  % 
   %  % BB1 =  J_hjnt\B11  - J_hjnt\ Jdot_hjnt*omega_hjnt;
   %  % BB2 = J_hjnt\R_sphr'*utils.T1_fun(r_cPend_rel_oSphr);
   %  % 
   %  % 
   %  % 
   %  % 
   %  % omega_hndl2 = omega_sphr + R_base1*[omega_hjnt(1); 0; 0] ...
   %  %                          + R_base2*[omega_hjnt(2); 0; 0];
   %  % alpha_hndl2_des = alpha_sphr ...
   %  %     + R_base1*[alpha_hjnt_des(1); 0; 0]  ...
   %  %     + R_base2*[alpha_hjnt_des(2); 0; 0]  ...
   %  %     + cross(omega_sphr, R_base1*[omega_hjnt(1); 0; 0]) ...
   %  %     + cross(omega_sphr, R_base2*[omega_hjnt(2); 0; 0]) ...
   %  %     + cross(R_base1*[omega_hjnt(1); 0; 0], R_base2*[omega_hjnt(2); 0; 0]);
   %  % check_alpha_hjnt_des = cross(alpha_hndl2_des, r_cPend_rel_oSphr) + ...
   %  %                        cross(omega_hndl2, cross(omega_hndl2, r_cPend_rel_oSphr)) - a_cPend_rel_oSphr_des;
   %  % if norm(check_alpha_hjnt_des) > 1e-5
   %  %     fprintf("t = %f, Invalid error in check_alpha_hjnt_des\n", t)
   %  % end    
   %  % 
   %  % % Actual acceleration of COM (relative to origin) in helper frame
   %  % alpha_cPend_rel_oSphr = J_pend\(-Jdot_pend*omega_cPend_rel_oSphr + a_cPend_rel_oSphr);
   %  % check_alpha_cPend_rel_oSphr = ...
   %  %     J_pend*alpha_cPend_rel_oSphr +  Jdot_pend*omega_cPend_rel_oSphr ...
   %  %     - a_cPend_rel_oSphr;
   %  % if norm(check_alpha_cPend_rel_oSphr) > 1e-8
   %  %     fprintf("t = %f, Invalid error in com acceleration conversion in helper frame\n", t)
   %  % end  
   % 
   %  % Output asssignment
   %  linKin_cPend_rel_oSphr(:, 1) = r_cPend_rel_oSphr;
   %  linKin_cPend_rel_oSphr(:, 2) = v_cPend_rel_oSphr;
   %  linKin_cPend_rel_oSphr(:, 3) = a_cPend_rel_oSphr;
   % 
   %  rotKin_cPend_rel_oSphr(:, 1) = theta_cPend_rel_oSphr;
   %  rotKin_cPend_rel_oSphr(:, 2) = omega_cPend_rel_oSphr;
   %  % rotKin_cPend_rel_oSphr(:, 3) = alpha_cPend_rel_oSphr;
   % 
   %  linKin_cPend_rel_oSphr_des(:, 1) = r_cPend_rel_oSphr_des;
   %  linKin_cPend_rel_oSphr_des(:, 2) = v_cPend_rel_oSphr_des;
   %  linKin_cPend_rel_oSphr_des(:, 3) = a_cPend_rel_oSphr_des;
   % 
   %  rotKin_cPend_rel_oSphr_des(:, 1) = theta_cPend_rel_oSphr_des;
   %  rotKin_cPend_rel_oSphr_des(:, 2) = omega_cPend_rel_oSphr_des;
   %  rotKin_cPend_rel_oSphr_des(:, 3) = alpha_cPend_rel_oSphr_des;
   % 
   %  p_plnt_des(7 + 1: 7 + nHndl, :) = theta_hjnt_des;
   %  v_plnt_des(6 + 1: 6 + nHndl, :) = omega_hjnt_des;
   %  % a_plt_des(6 + 1:6 + nHndl, :) = alpha_hjnt_des;

case core.enums.ControlMode.SphrKinTracker

    % q1 = params.ctrl.q1;
    % q2 = params.ctrl.q2;
    % % beta = params.ctrl.beta;
    % gamma = params.ctrl.gamma;
    % lambda = params.ctrl.lambda;
    % % eta = params.ctrl.eta;
    % k = params.ctrl.k;
    % kb1 = params.ctrl.kb1;
    % % kb2 = params.ctrl.kb2;
    % 
    % alphax_sphr_des = 0;
    % alphay_sphr_des = 0;
    % 
    % p_tar = r_oSphr(1:2, 1);
    % v_tar = v_oSphr(1:2, 1);
    % 
    % z1_tar = p_tar - p_trck_ref(1:2, 1);
    % z1dot_tar = v_tar - v_trck_ref(1:2, 1);
    % 
    % ubar1_tar = -k.*z1_tar - z1_tar./(2*(kb1.^2 - z1_tar.^2)) + v_trck_ref(1:2, 1);    
    % ubar1dot_tar = -k.*z1dot_tar  - (z1dot_tar.*(2*(kb1.^2 - z1_tar.^2))...
    %             -4*z1_tar.*z1dot_tar)./(2*(kb1.^2 - z1_tar.^2)).^2 + a_trck_ref(1:2, 1);
    % 
    % z2_tar = v_tar - ubar1_tar;
    % 
    % sprim_integrand_tar = lambda.*sign(z2_tar) ...
    %                  + gamma.*abs(z2_tar).^(q1./q2).*sign(z2_tar);
    % s_tar = z2_tar + sprim_integral_tar;
    % % ubar2_tar = -ubar1dot_tar - lambda.*sign(z2_tar) ...
    % %         - gamma.*abs(z2_tar).^(q1./q2).*sign(z2_tar) ...
    % %         - s_tar.*0 - beta.*(kb2.^2 - s_tar.^2).*s_tar ...
    % %         - eta.*sign(s_tar);    
    %% Calculate control desired states and control input

   %  a_oSphr_des_fGlbl = a_trck_ref(1:3, 1);
   % 
   %  % Predict dynamics
   %  if config.sol.baseSurfaceContact == core.contact.enums.SurfaceContactType.IdealRotation
   %      [ ~, ~, ~, ~, ...
   %          M_dyn, C_dyn, G_dyn, F_dyn ...    
   %          ] = dyn_plant(x_plant, params, config);
   %      % M_dyn_orig = M_dyn;
   %      % M_dyn = [M_dyn(:, 1:3)*R_sphr', M_dyn(:, 4:end)];
   %      % a_oSphr_des_fGlbl = [ubar2_tar; 0];
   %      % 
   %      % 
   %      % omegax_sphr_des_fGlbl = -v_oSphr_des_fGlbl(2)/params.robot.sphr.rad;
   %      % omegay_sphr_des_fGlbl = v_oSphr_des_fGlbl(1)/params.robot.sphr.rad;
   % 
   %      alphax_sphr_des = -a_oSphr_des_fGlbl(2)/params.robot.sphr.rad;
   %      alphay_sphr_des = a_oSphr_des_fGlbl(1)/params.robot.sphr.rad;
   %      % 
   % 
   %      a_target = [alphax_sphr_des;
   %                  alphay_sphr_des];
   % 
   %      sec1 = 1:2; % Target 
   %      sec2 = 3; 
   %      sec3 = 3 + 1:3 + nHndl;
   %      E_dyn = zeros(plnt_nv - 3, 1);
   % 
   % 
   %  else
   %      a_target = a_oSphr_des_fGlbl(1:2, 1);
   %      [ M_dyn, C_dyn, G_dyn, F_dyn] = dyn_plant(x_plant, params, config);
   %      [Fn_cntc, Ff_cntc, r_cntc_rel_oSphr_fGlbl] = dyn_cntc(r_oSphr, v_oSphr, quat_sphr, omega_sphr, params);      
   %      F_cntc_fGlbl = [
   %          Ff_cntc;
   %          Fn_cntc
   %          ];
   % 
   %      E_dyn = [
   %          F_cntc_fGlbl;
   %          R_sphr'*cross(r_cntc_rel_oSphr_fGlbl, F_cntc_fGlbl);
   %          zeros(nHndl, 1);
   %      ];
   %      sec1 = 1:2; % Target 
   %      sec2 = 3:6; 
   %      sec3 = 6 + 1:6 + nHndl;           
   %  end
   % 
   % 
   %  M11 = M_dyn(sec1, sec1);
   %  M12 = M_dyn(sec1, sec2);
   %  M13 = M_dyn(sec1, sec3);
   % 
   %  M21 = M_dyn(sec2, sec1);
   %  M22 = M_dyn(sec2, sec2);
   %  M23 = M_dyn(sec2, sec3);
   % 
   %  M31 = M_dyn(sec3, sec1);
   %  M32 = M_dyn(sec3, sec2);
   %  M33 = M_dyn(sec3, sec3);
   % 
   %  H1 = C_dyn(sec1, 1) + G_dyn(sec1, 1);
   %  H2 = C_dyn(sec2, 1) + G_dyn(sec2, 1);
   %  H3 = C_dyn(sec3, 1) + G_dyn(sec3, 1);
   % 
   % 
   %  F1 = F_dyn(sec1, :);
   %  F2 = F_dyn(sec2, :);
   %  F3 = F_dyn(sec3, :);
   % 
   %  E1 = E_dyn(sec1, :);
   %  E2 = E_dyn(sec2, :);
   %  E3 = E_dyn(sec3, :);
   % 
   %  A_mod = [
   %      M12 M13 F1;
   %      M22 M23 F2;
   %      M32 M33 -F3;
   %      ];
   % 
   %  B_mod = [
   %      E1 - H1 - M11*a_target;
   %      E2 - H2 - M21*a_target;
   %      E3 - H3 - M31*a_target
   %      ];
   %  x_mod = A_mod\B_mod;
   % 
   % 
   %  % u_act(1:nu, 1) = x_mod(end - nHndl + 1:end, 1)*0;
   % 
   %  % 
   %  % a_other = x_mod(1:end - nHndl);
   %  % a_test = [a_target; a_other];
   %  % err = M_dyn*a_test + C_dyn + G_dyn - F_dyn*u_act - E_dyn;
   %  % aa = norm(err);
   %  % if aa > 1e-10
   %  %     keyboard
   %  % end
   % 
   %  %% Control Desired States
   %  r_oSphr_des_fGlbl = p_trck_ref(1:3, 1);
   %  quat_sphr_des = [1; zeros(3, 1)];
   %  theta_hjnt_des = zeros(nHndl, 1);
   % 
   %  v_oSphr_des_fGlbl = v_trck_ref(1:3, 1);
   %  omega_sphr_des_fSphr = zeros(3, 1);
   %  omega_hjnt_des = zeros(nHndl, 1);
   % 
   %  if config.sol.baseSurfaceContact == core.contact.enums.SurfaceContactType.IdealRotation
   %      alphaz_sphr_des_fGlbl = x_mod(1);
   %      alpha_sphr_des_fGlbl = [
   %          alphax_sphr_des;
   %          alphay_sphr_des
   %          alphaz_sphr_des_fGlbl
   %          ];
   %      alpha_sphr_des_fSphr = R_sphr'*alpha_sphr_des_fGlbl;
   % 
   %      alpha_hjnt_des = x_mod(2:2 + nHndl - 1, 1);
   %  else
   %    alpha_sphr_des_fSphr = x_mod(3:5, 1);
   %    alpha_hjnt_des = x_mod(6 + 1:6 + nHndl, 1);
   %  end
   % 
   % 
   % 
   %  p_plnt_des = [
   %     r_oSphr_des_fGlbl;
   %     quat_sphr_des;
   %     theta_hjnt_des
   %  ];
   %  v_plnt_des = [
   %      v_oSphr_des_fGlbl;
   %      omega_sphr_des_fSphr;
   %      omega_hjnt_des];
   % 
   % 
   %  a_plnt_des = [
   %      a_oSphr_des_fGlbl;
   %      alpha_sphr_des_fSphr;
   %      alpha_hjnt_des
   %      ];
   % 
   %  z1 = [
   %      z1_tar
   %      ];
   %  z2 = [
   %      z2_tar
   %      ];
   %  s = [
   %      s_tar;
   %      ];
   % 
   % ubar1 = [
   %     ubar1_tar
   %     ];
   % ubar1dot = [
   %     ubar1dot_tar
   %     ];
   %  xdot_ctrl = [
   %      sprim_integrand_tar
   %      ];

case core.enums.ControlMode.HndlKinTracker
    % p = [
    %     theta_lMtr_fLpin;
    %     theta_rMtr_fRpin
    %     ];
    % v = [
    %     omega_lMtr_fLpin;
    %     omega_rMtr_fRpin
    %     ];
    % 
    % 
    % p_des = [
    %     theta_lmtr_des;
    %     theta_rmtr_des];
    % v_des = [
    %     omega_lmtr_des;
    %     omega_rmtr_des
    %     ];
    % a_des = [
    %     alpha_lmtr_des;
    %     alpha_rmtr_des
    %     ];
    % 
    % M11 = M_dyn_min(1:3, 1:3);
    % M12 = M_dyn_min(1:3, 4:5);
    % M21 = M_dyn_min(4:5, 1:3);
    % M22 = M_dyn_min(4:5, 4:5);
    % 
    % H1 = C_dyn_min(1:3, 1) + G_dyn_min(1:3, 1);
    % H2 = C_dyn_min(4:5, 1) + G_dyn_min(4:5, 1);
    % 
    % M_prim = M22 - M21*(M11\M12);
    % H_prim = H2 - M21*(M11\H1);
    % u_eq_dyn = H_prim + M_prim*a_des;

    %% Gather control data
end
end
% last_time = t;
end


function [r] = conv_cpend_pos_forw(theta)
    r = [ -sin(theta(2));
           cos(theta(2))*sin(theta(1));
          -cos(theta(2))*cos(theta(1))];
end
function [theta] = conv_cpend_pos_backw(r)
    theta = zeros(2, 1);
    r = r/norm(r);
    theta(1) = atan2(r(2), -r(3));
    theta(2) = -asin(r(1));
end
function J = cal_cpend_jacob(theta)
    phi = theta(1);
    psi = theta(2);
    J = [ 0,                -cos(psi);
         cos(phi)*cos(psi), -sin(phi)*sin(psi);
         cos(psi)*sin(phi),  cos(phi)*sin(psi)];
end
function Jdot = cal_cpend_jac_derivative(theta, omega)
    Jdot = zeros(3, 2);
    Jdot(1, 2) =   sin(theta(2))*omega(2);
    Jdot(2, 1) = - cos(theta(2))*sin(theta(1))*omega(1) - cos(theta(1))*sin(theta(2))*omega(2);
    Jdot(2, 2) = - cos(theta(1))*sin(theta(2))*omega(1) - cos(theta(2))*sin(theta(1))*omega(2);
    Jdot(3, 1) =   cos(theta(1))*cos(theta(2))*omega(1) - sin(theta(1))*sin(theta(2))*omega(2);
    Jdot(3, 2) =   cos(theta(1))*cos(theta(2))*omega(2) - sin(theta(1))*sin(theta(2))*omega(1);
end
function J = cal_cmech_jacob(theta)
    rho = theta(1);
    phi = theta(2);
    psi = theta(3);
    J = [
        cos(phi)*cos(psi), -rho*sin(phi)*cos(psi), -rho*cos(phi)*sin(psi); ...
        cos(phi)*sin(psi), -rho*sin(phi)*sin(psi),  rho*cos(phi)*cos(psi); ...
        sin(phi),           rho*cos(phi)         ,  0];
end


function [r] = conv_cmech_pos_forw(theta)
    rho = theta(1);
    phi = theta(2);
    psi = theta(3);
    r = [rho*cos(phi)*cos(psi);
         rho*cos(phi)*sin(psi);
         rho*sin(phi)];
end

function [theta] = conv_cmech_pos_backw(r)
        rho = norm(r);
        psi = atan2(r(2), r(1));
        if norm(sin(psi)) < 5*eps
            phi = atan2(r(3), r(1)/cos(psi));
        else
            phi = atan2(r(3), r(2)/sin(psi));
        end
        theta = [rho; phi; psi];
end

function Jdot = cal_cmech_jac_derivative(theta, omega)
    rho = theta(1);
    phi = theta(2);
    psi = theta(3);

    rhodot = omega(1);
    phidot = omega(2);
    psidot = omega(3);

    Jdot = zeros(3, 3);
    Jdot(1, 1) = - phidot*sin(phi)*cos(psi) - psidot*cos(phi)*sin(psi);
    Jdot(2, 1) = - phidot*sin(phi)*sin(psi) - psidot*cos(phi)*cos(psi);
    Jdot(3, 1) =   cos(phi)*phidot;
    
    Jdot(1, 2) = - rhodot*sin(phi)*cos(psi) - phidot*cos(phi)*cos(psi) + psidot*sin(phi)*sin(psi);
    Jdot(1, 3) = - rhodot*cos(phi)*sin(psi) + phidot*sin(phi)*sin(psi) - psidot*cos(phi)*cos(psi);

    Jdot(2, 2) = - rhodot*sin(phi)*sin(psi) - phidot*cos(phi)*sin(psi) - psidot*rho*sin(phi)*cos(psi);
    Jdot(2, 3) =   rhodot*cos(phi)*cos(psi) - phidot*sin(phi)*cos(psi) - psidot*rho*cos(phi)*sin(psi);

    Jdot(3, 2) = - phidot*sin(phi);
end

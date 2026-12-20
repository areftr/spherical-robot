function [...
    M_dyn, C_dyn, G_dyn, F_dyn, ...
    M_dyn_min, C_dyn_min, G_dyn_min, F_dyn_min, ...    
    M_dyn_aug, C_dyn_aug, G_dyn_aug, F_dyn_aug, ...
    M_dyn_sphr, C_dyn_sphr, G_dyn_sphr, F_dyn_sphr, ...
    M_dyn_sHndl_arr, C_dyn_sHndl_arr, G_dyn_sHndl_arr, F_dyn_sHndl_arr, K_dyn_sHndl_arr, D_dyn_sHndl_arr, ...
    M_dyn_dHndl1_arr, C_dyn_dHndl1_arr, G_dyn_dHndl1_arr, F_dyn_dHndl1_arr, K_dyn_dHndl1_arr, D_dyn_dHndl1_arr,...
    M_dyn_dHndl2_arr, C_dyn_dHndl2_arr, G_dyn_dHndl2_arr, F_dyn_dHndl2_arr, K_dyn_dHndl2_arr, D_dyn_dHndl2_arr] = ...
        dyn_plant(x_plant, params, config)

%% Parameters

% n = params.sys.plant.n;
% nu = params.sys.plant.nu;
np = params.sys.plant.np;
nv = params.sys.plant.nv;

nHndl = params.robot.nHndl;
nShndl = params.robot.nShndl;
nDhndl = params.robot.nDhndl;

g = params.env.g;

%% Equations
M_dyn_aug = zeros(6 + nHndl + 3, 6 + nHndl + 3);
C_dyn_aug = zeros(6 + nHndl + 3, 1);
G_dyn_aug = zeros(6 + nHndl + 3, 1);
F_dyn_aug = zeros(6 + nHndl + 3, nHndl);

M_dyn_sphr = zeros(6, 6 + nHndl);
C_dyn_sphr = zeros(6, 1);
G_dyn_sphr = zeros(6, 1);
F_dyn_sphr = zeros(6, nHndl);

M_dyn_sHndl_arr = zeros(6, 7, nShndl);
C_dyn_sHndl_arr = zeros(6, 1, nShndl);
G_dyn_sHndl_arr = zeros(6, 1, nShndl);
K_dyn_sHndl_arr = zeros(6, 1, nShndl);
D_dyn_sHndl_arr = zeros(6, 1, nShndl);
F_dyn_sHndl_arr = zeros(6, 1, nShndl);


M_dyn_dHndl1_arr = zeros(6, 8, nDhndl);
C_dyn_dHndl1_arr = zeros(6, 1, nDhndl);
G_dyn_dHndl1_arr = zeros(6, 1, nDhndl);
K_dyn_dHndl1_arr = zeros(6, 1, nDhndl);
D_dyn_dHndl1_arr = zeros(6, 1, nDhndl);
F_dyn_dHndl1_arr = zeros(6, 1, nDhndl);

M_dyn_dHndl2_arr = zeros(6, 8, nDhndl);
C_dyn_dHndl2_arr = zeros(6, 1, nDhndl);
G_dyn_dHndl2_arr = zeros(6, 1, nDhndl);
K_dyn_dHndl2_arr = zeros(6, 1, nDhndl);
D_dyn_dHndl2_arr = zeros(6, 1, nDhndl);
F_dyn_dHndl2_arr = zeros(6, 1, nDhndl);



M_dyn = zeros(6 + nHndl, 6 + nHndl);
C_dyn = zeros(6 + nHndl, 1);
G_dyn = zeros(6 + nHndl, 1);
F_dyn = zeros(6 + nHndl, nHndl);


M_dyn_min = zeros(3 + nHndl, 3 + nHndl);
C_dyn_min = zeros(3 + nHndl, 1);
G_dyn_min = zeros(3 + nHndl, 1);
F_dyn_min = zeros(3 + nHndl, nHndl);

%% States
r_oSphr = x_plant(1:3, :);
quat_sphr = x_plant(4:7, :);
if norm(quat_sphr) < 2*eps
    quat_sphr(1) = 1;
end
quat_sphr = quat_sphr/norm(quat_sphr);
theta_hjnt = x_plant(7 + 1:7 + nHndl);
omega_sphr = x_plant(np + 4:np + 6, :);
omega_hjnt = x_plant(np + 7:end, :);

%% Sphere
R_sphr = rotation.quat2rotm(quat_sphr');

mass_sphr = params.robot.sphr.mass;


r_cSphr_rel_oSphr_fSphr = params.robot.sphr.r_c_rel_o;
r_cSphr_rel_oSphr = R_sphr*r_cSphr_rel_oSphr_fSphr;


OMEGA_sphr = rotation.mat_from_dual(omega_sphr);
omega_sphr_fSphr = R_sphr'*omega_sphr;
W_sphr = [0; 0; -g*mass_sphr];


M_dyn_sphr(1:3, 1:3) = eye(3)*mass_sphr;
M_dyn_sphr(1:3, 4:6) = -mass_sphr*utils.T1_fun(r_cSphr_rel_oSphr);
C_dyn_sphr(1:3, :) = mass_sphr*OMEGA_sphr^2*r_cSphr_rel_oSphr;
    
G_dyn_sphr(1:3, 1) = -W_sphr;

I_sphr_oSphr_fSphr = params.robot.sphr.I_o;
I_sphr_oSphr = R_sphr*I_sphr_oSphr_fSphr*R_sphr';

M_dyn_sphr(4:6, 1:3) = mass_sphr*utils.T1_fun(r_cSphr_rel_oSphr);
M_dyn_sphr(4:6, 4:6) = I_sphr_oSphr;
C_dyn_sphr(4:6, :) = OMEGA_sphr*I_sphr_oSphr*omega_sphr;
    
G_dyn_sphr(4:6, :) = -cross(r_cSphr_rel_oSphr, W_sphr);


%% Handles
for iShndl = 1:nShndl
    if params.robot.hndl(iShndl).child ~= 0
        error("Internal Error")
    end
        M_dyn_hndl = zeros(6, 7);
        C_dyn_hndl = zeros(6, 1);
        G_dyn_hndl = zeros(6, 1);
        F_dyn_hndl = zeros(6, 1);
        D_dyn_hndl = zeros(6, 1);
        K_dyn_hndl = zeros(6, 1);
 
        hndl = params.robot.hndl(iShndl);
        [M_dyn_hndl, C_dyn_hndl, G_dyn_hndl, F_dyn_hndl, K_dyn_hndl, D_dyn_hndl] = ...
                cal_hndl1_dyn(M_dyn_hndl, C_dyn_hndl, G_dyn_hndl, F_dyn_hndl, K_dyn_hndl, D_dyn_hndl, ...
                    hndl, theta_hjnt(iShndl), omega_hjnt(iShndl), ...
                    R_sphr, omega_sphr_fSphr, ...
                    g);


        R_base_rel_sphr = hndl.R_base_rel_prnt;
        R_base = R_sphr*R_base_rel_sphr;
        r_oHndl_rel_oSphr_fSphr = hndl.r_o_rel_oPrnt_fPrnt;


        [M_dyn_sphr, C_dyn_sphr, G_dyn_sphr] = ...
            sum_dyn(M_dyn_sphr, C_dyn_sphr, G_dyn_sphr, ...
                iShndl, 1, R_sphr, r_oHndl_rel_oSphr_fSphr, ...
                M_dyn_hndl, C_dyn_hndl, G_dyn_hndl);
        
        M2_dyn_hndl_base = R_base'*M_dyn_hndl(4:6, :);
        C2_dyn_hndl_base = R_base'*C_dyn_hndl(4:6, :);
        G2_dyn_hndl_base = R_base'*G_dyn_hndl(4:6, :);
        F2_dyn_hndl_base = R_base'*F_dyn_hndl(4:6, :);
        K2_dyn_hndl_base = R_base'*K_dyn_hndl(4:6, :);
        D2_dyn_hndl_base = R_base'*D_dyn_hndl(4:6, :);

        M_dyn_aug(6 + iShndl, 1:6) = M2_dyn_hndl_base(1, 1:6);
        M_dyn_aug(6 + iShndl, 6 + iShndl) = M2_dyn_hndl_base(1, 7);
    
        C_dyn_aug(6 + iShndl, 1) = C2_dyn_hndl_base(1) + D2_dyn_hndl_base(1);
        G_dyn_aug(6 + iShndl, 1) = G2_dyn_hndl_base(1) + K2_dyn_hndl_base(1);
        F_dyn_aug(6 + iShndl, iShndl) = F2_dyn_hndl_base(1);

    
        M_dyn_sHndl_arr(:, :, iShndl) = M_dyn_hndl;
        C_dyn_sHndl_arr(:, :, iShndl) = C_dyn_hndl;
        G_dyn_sHndl_arr(:, :, iShndl) = G_dyn_hndl;
        F_dyn_sHndl_arr(:, :, iShndl) = F_dyn_hndl;
        K_dyn_sHndl_arr(:, :, iShndl) = K_dyn_hndl;
        D_dyn_sHndl_arr(:, :, iShndl) = D_dyn_hndl;
end
for iDhndl = 1:nDhndl
    idx1 = nShndl + 2*iDhndl - 1;    
    idx2 = nShndl + 2*iDhndl;
    idx = idx1:idx2;

    hndl1 = params.robot.hndl(idx1);
    hndl2 = params.robot.hndl(idx2);

    M_dyn_dHndl1 = zeros(6, 8);
    C_dyn_dHndl1 = zeros(6, 1);
    G_dyn_dHndl1 = zeros(6, 1);
    F_dyn_dHndl1 = zeros(6, 1);
    K_dyn_dHndl1 = zeros(6, 1);
    D_dyn_dHndl1 = zeros(6, 1);

    [M_dyn_dHndl1, C_dyn_dHndl1, G_dyn_dHndl1, F_dyn_dHndl1, K_dyn_dHndl1, D_dyn_dHndl1] = ...
            cal_hndl1_dyn(M_dyn_dHndl1, C_dyn_dHndl1, G_dyn_dHndl1, F_dyn_dHndl1, K_dyn_dHndl1, D_dyn_dHndl1, ...
                params.robot.hndl(idx1), theta_hjnt(idx1), omega_hjnt(idx1), ...
                R_sphr, omega_sphr_fSphr, ...
                g );


    M_dyn_dHndl2 = zeros(6, 8);
    C_dyn_dHndl2 = zeros(6, 1);
    G_dyn_dHndl2 = zeros(6, 1);
    F_dyn_dHndl2 = zeros(6, 1);
    K_dyn_dHndl2 = zeros(6, 1);
    D_dyn_dHndl2 = zeros(6, 1);


    [M_dyn_dHndl2, C_dyn_dHndl2, G_dyn_dHndl2, F_dyn_dHndl2, K_dyn_dHndl2, D_dyn_dHndl2] = ...
            cal_hndl2_dyn(M_dyn_dHndl2, C_dyn_dHndl2, G_dyn_dHndl2, F_dyn_dHndl2, K_dyn_dHndl2, D_dyn_dHndl2, ...
                params.robot.hndl(idx1), params.robot.hndl(idx2), ...
                theta_hjnt(idx1), omega_hjnt(idx1), ...
                theta_hjnt(idx2), omega_hjnt(idx2),...
                R_sphr, omega_sphr_fSphr, ...
                g);        

    theta_hjnt1 = theta_hjnt(idx1);
    R_hndl1_rel_base1 = rotation.Rx(theta_hjnt1);
    R_base1_rel_sphr = hndl1.R_base_rel_prnt;
    R_base2_rel_hndl1 = hndl2.R_base_rel_prnt;
    R_base2_rel_base1 = R_hndl1_rel_base1*R_base2_rel_hndl1;
    R_base2_rel_sphr = R_base1_rel_sphr*R_base2_rel_base1;

    R_base1 = R_sphr*R_base1_rel_sphr;
    R_base2 = R_sphr*R_base2_rel_sphr;

    r_oHndl2_rel_oHndl1_fHndl1 = hndl2.r_o_rel_oPrnt_fPrnt;
    r_oHndl2_rel_oHndl1_fBase1 = R_hndl1_rel_base1*r_oHndl2_rel_oHndl1_fHndl1;
    r_oHndl2_rel_oHndl1_fSphr = R_base1_rel_sphr*r_oHndl2_rel_oHndl1_fBase1;
    r_oHndl1_rel_oSphr_fSphr = hndl1.r_o_rel_oPrnt_fPrnt;


    [M_dyn_dHndl1, C_dyn_dHndl1, G_dyn_dHndl1] = ...
        sum_dyn(M_dyn_dHndl1, C_dyn_dHndl1, G_dyn_dHndl1, ...
            [1, 2], [1, 2], R_sphr, r_oHndl2_rel_oHndl1_fSphr, ...
            M_dyn_dHndl2, C_dyn_dHndl2, G_dyn_dHndl2);

    [M_dyn_sphr, C_dyn_sphr, G_dyn_sphr] = ...
        sum_dyn(M_dyn_sphr, C_dyn_sphr, G_dyn_sphr, ...
            idx, [1, 2], R_sphr, r_oHndl1_rel_oSphr_fSphr, ...
            M_dyn_dHndl1, C_dyn_dHndl1, G_dyn_dHndl1);

    
        M_dyn_dHndl1_arr(:, :, iDhndl) = M_dyn_dHndl1;
        C_dyn_dHndl1_arr(:, :, iDhndl) = C_dyn_dHndl1;
        G_dyn_dHndl1_arr(:, :, iDhndl) = G_dyn_dHndl1;
        F_dyn_dHndl1_arr(:, :, iDhndl) = F_dyn_dHndl1;
        K_dyn_dHndl1_arr(:, :, iDhndl) = K_dyn_dHndl1;
        D_dyn_dHndl1_arr(:, :, iDhndl) = D_dyn_dHndl1;

        M2_dyn_dHndl1_fBase1 = R_base1'*M_dyn_dHndl1(4:6, :);
        C2_dyn_dHndl1_fBase1 = R_base1'*C_dyn_dHndl1(4:6, :);
        G2_dyn_dHndl1_fBase1 = R_base1'*G_dyn_dHndl1(4:6, :);
        F2_dyn_dHndl1_fBase1 = R_base1'*F_dyn_dHndl1(4:6, :);
        K2_dyn_dHndl1_fBase1 = R_base1'*K_dyn_dHndl1(4:6, :);
        D2_dyn_dHndl1_fBase1 = R_base1'*D_dyn_dHndl1(4:6, :);

        M_dyn_aug(6 + idx1, [1:6, 6 + idx]) = M2_dyn_dHndl1_fBase1(1, :);
        C_dyn_aug(6 + idx1, 1) = C2_dyn_dHndl1_fBase1(1, :) + D2_dyn_dHndl1_fBase1(1, :);
        G_dyn_aug(6 + idx1, 1) = G2_dyn_dHndl1_fBase1(1, :) + K2_dyn_dHndl1_fBase1(1, :);
        F_dyn_aug(6 + idx1, idx1) = F2_dyn_dHndl1_fBase1(1, :);


        M_dyn_dHndl2_arr(:, :, iDhndl) = M_dyn_dHndl2;
        C_dyn_dHndl2_arr(:, :, iDhndl) = C_dyn_dHndl2;
        G_dyn_dHndl2_arr(:, :, iDhndl) = G_dyn_dHndl2;
        F_dyn_dHndl2_arr(:, :, iDhndl) = F_dyn_dHndl2;
        K_dyn_dHndl2_arr(:, :, iDhndl) = K_dyn_dHndl2;
        D_dyn_dHndl2_arr(:, :, iDhndl) = D_dyn_dHndl2;

        M2_dyn_dHndl2_fBase2 = R_base2'*M_dyn_dHndl2(4:6, :);
        C2_dyn_dHndl2_fBase2 = R_base2'*C_dyn_dHndl2(4:6, :);
        G2_dyn_dHndl2_fBase2 = R_base2'*G_dyn_dHndl2(4:6, :);
        F2_dyn_dHndl2_fBase2 = R_base2'*F_dyn_dHndl2(4:6, :);
        K2_dyn_dHndl2_fBase2 = R_base2'*K_dyn_dHndl2(4:6, :);
        D2_dyn_dHndl2_fBase2 = R_base2'*D_dyn_dHndl2(4:6, :);

        M_dyn_aug(6 + idx2, [1:6, 6 + idx]) = M2_dyn_dHndl2_fBase2(1, :);
        C_dyn_aug(6 + idx2, 1) = C2_dyn_dHndl2_fBase2(1, :) + D2_dyn_dHndl2_fBase2(1, :);
        G_dyn_aug(6 + idx2, 1) = G2_dyn_dHndl2_fBase2(1, :) + K2_dyn_dHndl2_fBase2(1, :);
        F_dyn_aug(6 + idx2, idx2) = F2_dyn_dHndl2_fBase2(1, :);
end

M_dyn_aug(1:6, 1:6 + nHndl) = M_dyn_sphr;
C_dyn_aug(1:6, :) = C_dyn_sphr;
G_dyn_aug(1:6, :) = G_dyn_sphr;


%% Contact Point
if config.sol.baseSurfaceContact == core.contact.enums.SurfaceContactType.IdealRotation
    r_cntct_rel_oSphr = [0; 0; -params.robot.sphr.rad];
else
    r_cntct_rel_oSphr = [0; 0; -(params.robot.sphr.rad + r_oSphr(3))/2];        
end

M_dyn_aug(1:3, 6 + nHndl + 1:6 + nHndl + 3) = -eye(3);
M_dyn_aug(4:6, 6 + nHndl + 1:6 + nHndl + 3) = -utils.T1_fun(r_cntct_rel_oSphr);

if config.sol.baseSurfaceContact == core.contact.enums.SurfaceContactType.IdealRotation
        M_dyn_aug(6 + nHndl + 1:6 + nHndl + 3, 1:3) = eye(3);
        M_dyn_aug(6 + nHndl + 1:6 + nHndl + 3, 4:6) = -utils.T1_fun(r_cntct_rel_oSphr);
    
    
        % M_dyn(1:3, 1:3) = M_dyn_aug(9:11, 1:3);
        % M_dyn(1:3, 4:6) = M_dyn_aug(9:11, 4:6);
        % 
        % M_dyn(4:6, :) = M_dyn_aug(4:6, 1:8) + ...
        %                 M_dyn_aug(4:6, 9:11)*M_dyn_aug(1:3, 1:8);
        % C_dyn(4:6, :) = C_dyn_aug(4:6, :) ... 
        %               - M_dyn_aug(4:6, 9:11)*C_dyn_aug(1:3, :);
        % G_dyn(4:6, :) = G_dyn_aug(4:6, :) ... 
        %               - M_dyn_aug(4:6, 9:11)*G_dyn_aug(1:3, :);
        % F_dyn(4:6, :) = F_dyn_aug(4:6, :) ... 
        %               + M_dyn_aug(4:6, 9:11)*F_dyn_aug(1:3, :);
        % 
        % M_dyn(7:8, :) = M_dyn_aug(7:8, 1:8);
        % C_dyn(7:8, :) = C_dyn_aug(7:8, :);
        % G_dyn(7:8, :) = G_dyn_aug(7:8, :);
        % F_dyn(7:8, :) = F_dyn_aug(7:8, :);


        sec1 = [1:3, 6 + nHndl + 1:6 + nHndl + 3];
        sec2 = [4:6, 6 + 1:6 + nHndl];
        

        M_dyn_min = M_dyn_aug(sec2, sec2) - M_dyn_aug(sec2, sec1)*(M_dyn_aug(sec1, sec1)\M_dyn_aug(sec1, sec2));
        C_dyn_min = C_dyn_aug(sec2, :) ...
            -M_dyn_aug(sec2, sec1)*(M_dyn_aug(sec1, sec1)\C_dyn_aug(sec1, :));
        G_dyn_min = G_dyn_aug(sec2, :) ...
            - M_dyn_aug(sec2, sec1)*(M_dyn_aug(sec1, sec1)\G_dyn_aug(sec1, :));
        F_dyn_min = F_dyn_aug(sec2, :);


        M_dyn(1:3, 1:6) = M_dyn_aug(6 + nHndl + 1:6 + nHndl + 3, 1:6);
        % 
        M_dyn(4:6 + nHndl, 4:6 + nHndl) = M_dyn_min;
        C_dyn(4:6 + nHndl, 1) = C_dyn_min;
        G_dyn(4:6 + nHndl, 1) = G_dyn_min;
        F_dyn(4:6 + nHndl, :) = F_dyn_min;

     
elseif (config.sol.baseSurfaceContact == core.contact.enums.SurfaceContactType.SimscapeContactModel) || ...
        (config.sol.baseSurfaceContact == core.contact.enums.SurfaceContactType.CustomContactModel)
        M_dyn_aug(nv + 1:nv + 3, nv + 1:nv + 3) = eye(3);


        M_dyn = M_dyn_aug(1:6 + nHndl, 1:6 + nHndl);
        C_dyn = C_dyn_aug(1:6 + nHndl, 1);
        G_dyn = G_dyn_aug(1:6 + nHndl, 1);
        F_dyn = F_dyn_aug(1:6 + nHndl, 1:nHndl); 
else
        error("Invalid ground contact")
end
end

function [M_dyn_hndl, C_dyn_hndl, G_dyn_hndl, F_dyn_hndl, K_dyn_hndl, D_dyn_hndl,...
    R_hndl, omega_hndl_fSphr] = ...
            cal_hndl1_dyn(...
            M_dyn_hndl, C_dyn_hndl, G_dyn_hndl, F_dyn_hndl, K_dyn_hndl, D_dyn_hndl, ...
                hndl, theta_hjnt, omega_hjnt, ...
                R_sphr, omega_sphr_fSphr, ...
                g)
    OMEGA_sphr_fSphr = rotation.mat_from_dual(omega_sphr_fSphr);
    
    mass_hndl = hndl.mass;
    I_o_fHndl = hndl.I_o;

    R_base_rel_sphr = hndl.R_base_rel_prnt;
    R_base = R_sphr*R_base_rel_sphr;
    
    R_hndl_rel_base = rotation.Rx(theta_hjnt);
    R_hndl_rel_sphr = R_base_rel_sphr*R_hndl_rel_base;
    R_hndl = R_sphr*R_hndl_rel_sphr;


    r_c_rel_o_fHndl = hndl.r_c_rel_o;
    r_c_rel_o_fSphr = R_hndl_rel_sphr*r_c_rel_o_fHndl;
    r_o_rel_oSphr_fSphr = hndl.r_o_rel_oPrnt_fPrnt;
    r_c_rel_oSphr_fSphr = r_o_rel_oSphr_fSphr + r_c_rel_o_fSphr;
    r_o_rel_oSphr_fBase = R_base_rel_sphr'*r_o_rel_oSphr_fSphr;
    r_c_rel_o_fBase = R_hndl_rel_base*r_c_rel_o_fHndl;
    r_c_rel_o = R_base*r_c_rel_o_fBase;
    r_c_rel_oSphr_fBase = R_base_rel_sphr'*r_c_rel_oSphr_fSphr;
    r_c_rel_oSphr = R_base*r_c_rel_oSphr_fBase;

    r_o_rel_oSphr = R_base*r_o_rel_oSphr_fBase;

    W_hndl = [0; 0; -g*mass_hndl];

    omega_hndl_rel_sphr_fSphr = R_base_rel_sphr*[omega_hjnt; 0; 0];
    omega_hndl_fSphr = omega_sphr_fSphr + omega_hndl_rel_sphr_fSphr;

    
    I_oHndl_fBase = R_hndl_rel_base*I_o_fHndl*R_hndl_rel_base';


    OMEGA_hndl_rel_prnt_fSphr = rotation.mat_from_dual(omega_hndl_rel_sphr_fSphr);
    


    omega_sphr_fBase = R_base_rel_sphr'*omega_sphr_fSphr;
    OMEGA_sphr_fBase = R_base_rel_sphr'*OMEGA_sphr_fSphr*R_base_rel_sphr;
    OMEGA_hndl_sum_fSphr = ...
        + OMEGA_hndl_rel_prnt_fSphr^2 ...
        + 2*OMEGA_sphr_fSphr*OMEGA_hndl_rel_prnt_fSphr;

    OMEGA_lhdl_sum_fBase = R_base_rel_sphr'*OMEGA_hndl_sum_fSphr*R_base_rel_sphr;
    omega_lhdl_rel_sphr_fBase = R_base_rel_sphr'*omega_hndl_rel_sphr_fSphr;
    OMEGA_lhdl_rel_sphr_fBase = R_base_rel_sphr'*OMEGA_hndl_rel_prnt_fSphr*R_base_rel_sphr;



    M_dyn_hndl(1:3, 1:3) = mass_hndl*eye(3);
    M_dyn_hndl(1:3, 4:6) = -mass_hndl*utils.T1_fun(r_c_rel_oSphr);
    M_dyn_hndl(1:3, 7) = -mass_hndl*utils.T1_fun(r_c_rel_o)*R_base*[1;0;0];
    
    C_dyn_hndl(1:3, :) = R_base*mass_hndl*(...
        + OMEGA_sphr_fBase*OMEGA_sphr_fBase*r_c_rel_oSphr_fBase ...
        + OMEGA_lhdl_sum_fBase*r_c_rel_o_fBase...
        );
    G_dyn_hndl(1:3, :) = -W_hndl;

    I_oHndl = R_base*I_oHndl_fBase*R_base';

    % mixed_vec = mass_hndl*utils.T2_fun(r_c_rel_o_fBase, r_o_rel_oSphr_fBase);
    M_dyn_hndl(4:6, 1:3) = mass_hndl*utils.T1_fun(r_c_rel_o);
    M_dyn_hndl(4:6, 4:6) = I_oHndl + mass_hndl*utils.T2_fun(r_c_rel_o, r_o_rel_oSphr);
    M_dyn_hndl(4:6, 7) = I_oHndl*R_base*[1;0;0];        
    
    

    C_dyn_hndl(4:6, :) = R_base*(...
        + mass_hndl*cross(r_c_rel_o_fBase, OMEGA_sphr_fBase*OMEGA_sphr_fBase*r_o_rel_oSphr_fBase) ...  
        + (OMEGA_sphr_fBase)*I_oHndl_fBase*(omega_sphr_fBase )  ...
        + (OMEGA_lhdl_rel_sphr_fBase)*I_oHndl_fBase*(omega_lhdl_rel_sphr_fBase)  ...    
        + 2*(OMEGA_lhdl_rel_sphr_fBase)*I_oHndl_fBase*(omega_sphr_fBase)  ...
        + trace(I_oHndl_fBase)*cross(omega_sphr_fBase, omega_lhdl_rel_sphr_fBase) ...
        );
    
    
    G_dyn_hndl(4:6, :) = -cross(r_c_rel_o, W_hndl);
    F_dyn_hndl(4:6, :) = R_base*[1; 0; 0];

    K_dyn_hndl(4:6, :) = R_base*[hndl.k*theta_hjnt; 0; 0];
    D_dyn_hndl(4:6, :) = R_base*[hndl.c*omega_hjnt; 0; 0];
    
end



function [M_dyn_dHndl2, C_dyn_dHndl2, G_dyn_dHndl2, F_dyn_dHndl2, K_dyn_dHndl2, D_dyn_dHndl2] = ...
            cal_hndl2_dyn(...
            M_dyn_dHndl2, C_dyn_dHndl2, G_dyn_dHndl2, F_dyn_dHndl2, K_dyn_dHndl2, D_dyn_dHndl2, ...
                hndl1, hndl2, ...
                theta_hjnt1, omega_hjnt1, ...
                theta_hjnt2, omega_hjnt2, ...
                R_sphr, omega_sphr_fSphr, ...
                g)

    R_base1_rel_sphr = hndl1.R_base_rel_prnt;
    R_base1 = R_sphr*R_base1_rel_sphr;
    R_hndl1_rel_base1 = rotation.Rx(theta_hjnt1);
    R_hndl1_rel_sphr = R_base1_rel_sphr*R_hndl1_rel_base1;
    R_hndl1 = R_sphr*R_hndl1_rel_sphr;
    R_base2_rel_hndl1 = hndl2.R_base_rel_prnt;
    R_base2 = R_hndl1*R_base2_rel_hndl1;
    R_base2_rel_base1 = R_hndl1_rel_base1*R_base2_rel_hndl1;
    R_hndl2_rel_base2 = rotation.Rx(theta_hjnt2);
    R_hndl2 = R_base2*R_hndl2_rel_base2;


    omega_sphr = R_sphr*omega_sphr_fSphr;
    omega_hndl1_rel_base1 = [omega_hjnt1; 0; 0];
    omega_hndl2_rel_base2 = [omega_hjnt2; 0; 0];
    omega_hndl1 = omega_sphr + R_base1*omega_hndl1_rel_base1;
    omega_hndl2 = omega_sphr + R_base1*omega_hndl1_rel_base1 ...
                             + R_base2*omega_hndl2_rel_base2;
    OMEGA_sphr = rotation.mat_from_dual(omega_sphr);
    OMEGA_hndl1 = rotation.mat_from_dual(omega_hndl1);
    OMEGA_hndl2 = rotation.mat_from_dual(omega_hndl2);
    OMEGA_hndl1_rel_base1 = rotation.mat_from_dual(omega_hndl1_rel_base1);
    
    mass_hndl2 = hndl2.mass;
    I_oHndl2_fHndl2 = hndl2.I_o;
    I_hdnl2_oHndl2 = R_hndl2*I_oHndl2_fHndl2*R_hndl2';

    r_cHndl2_rel_oHndl2_fHndl2 = hndl2.r_c_rel_o;
    r_oHndl2_rel_oHndl1_fHndl1 = hndl2.r_o_rel_oPrnt_fPrnt;
    r_cHndl2_rel_oHndl2 = R_hndl2*r_cHndl2_rel_oHndl2_fHndl2;
    r_oHndl2_rel_oHndl1 = R_hndl1*r_oHndl2_rel_oHndl1_fHndl1;
    r_cHndl2_rel_oHndl1 = r_oHndl2_rel_oHndl1 + r_cHndl2_rel_oHndl2;
    r_oHndl1_rel_oSphr_fSphr = hndl1.r_o_rel_oPrnt_fPrnt;
    r_oHndl1_rel_oSphr = R_sphr*r_oHndl1_rel_oSphr_fSphr;
    r_oHndl2_rel_oSphr = r_oHndl1_rel_oSphr + r_oHndl2_rel_oHndl1;
    r_cHndl2_rel_oSphr = r_cHndl2_rel_oHndl1 + r_oHndl1_rel_oSphr;

    W_hndl2 = [0; 0; -g*mass_hndl2];
    
    
    alphe_eq = OMEGA_sphr*R_base1*omega_hndl1_rel_base1 ...
             + OMEGA_sphr*R_base2*omega_hndl2_rel_base2 ...
             + (R_base1*OMEGA_hndl1_rel_base1)...
              *(R_base2_rel_base1*omega_hndl2_rel_base2);


    M_dyn_dHndl2(1:3, 1:3) = mass_hndl2*eye(3);
    M_dyn_dHndl2(1:3, 4:6) = -mass_hndl2*utils.T1_fun(r_cHndl2_rel_oSphr);
    M_dyn_dHndl2(1:3, 7) = -mass_hndl2*utils.T1_fun(r_cHndl2_rel_oHndl1)*R_base1*[1;0;0];
    M_dyn_dHndl2(1:3, 8) = -mass_hndl2*utils.T1_fun(r_cHndl2_rel_oHndl2)*R_base2*[1;0;0];

   C_dyn_dHndl2(1:3, 1) = mass_hndl2*(...
       OMEGA_sphr*OMEGA_sphr*r_oHndl1_rel_oSphr ...
     + OMEGA_hndl1*OMEGA_hndl1*r_oHndl2_rel_oHndl1 ...
     + OMEGA_hndl2*OMEGA_hndl2*r_cHndl2_rel_oHndl2 ...
     + cross(alphe_eq, r_cHndl2_rel_oHndl2) ...
     + cross(OMEGA_sphr*(R_base1*omega_hndl1_rel_base1), r_oHndl2_rel_oHndl1) ...
     );

   G_dyn_dHndl2(1:3, :) = -W_hndl2 ;


   M_dyn_dHndl2(4:6, 1:3) = mass_hndl2*utils.T1_fun(r_cHndl2_rel_oHndl2);
   M_dyn_dHndl2(4:6, 4:6) = I_hdnl2_oHndl2 + mass_hndl2*utils.T2_fun(r_cHndl2_rel_oHndl2, r_oHndl2_rel_oSphr);    
   M_dyn_dHndl2(4:6, 7) = (I_hdnl2_oHndl2 + mass_hndl2*utils.T2_fun(r_cHndl2_rel_oHndl2, r_oHndl2_rel_oHndl1))*R_base1*[1;0;0];
   M_dyn_dHndl2(4:6, 8) = I_hdnl2_oHndl2*R_base2*[1;0;0];

   C_dyn_dHndl2(4:6, :) = (OMEGA_hndl2*I_hdnl2_oHndl2*omega_hndl2 ...
        + I_hdnl2_oHndl2*alphe_eq ...
        + mass_hndl2*cross(r_cHndl2_rel_oHndl2, ...
           + OMEGA_sphr*OMEGA_sphr*r_oHndl1_rel_oSphr ...
           + OMEGA_hndl1*OMEGA_hndl1*r_oHndl2_rel_oHndl1 ...
           + cross(OMEGA_sphr*R_base1*omega_hndl1_rel_base1, r_oHndl2_rel_oHndl1))...
           );

   G_dyn_dHndl2(4:6, :) = - cross(r_cHndl2_rel_oHndl2, W_hndl2);
   F_dyn_dHndl2(4:6, :) = R_base2*[1; 0; 0];

   K_dyn_dHndl2(4:6, :) = R_base2*[hndl2.k*theta_hjnt2; 0; 0];
   D_dyn_dHndl2(4:6, :) = R_base2*[hndl2.c*omega_hjnt2; 0; 0];
end



function [M_dyn_prnt, C_dyn_prnt, G_dyn_prnt] = ...
            sum_dyn(M_dyn_prnt, C_dyn_prnt, G_dyn_prnt, ...
                idx_prnt, idx_child, R_sphr, r_o_rel_oPrnt_fSphr, ...
                M_dyn_child, C_dyn_child, G_dyn_child)

    % M_dyn_prnt(1:3, 1:6) = M_dyn_prnt(1:3, 1:6) + M_dyn_child(1:3, 1:6);
    % M_dyn_prnt(1:3, 6 + idx_prnt) = M_dyn_prnt(1:3, 6 + idx_prnt) + M_dyn_child(1:3, 6 + idx_child);
    % C_dyn_prnt(1:3, :) = C_dyn_prnt(1:3, :) + C_dyn_child(1:3, :);
    % G_dyn_prnt(1:3, :) = G_dyn_prnt(1:3, :) + G_dyn_child(1:3, :);
    % 
    % M_dyn_prnt(4:6, 1:6) = M_dyn_prnt(4:6, 1:6) + M_dyn_child(4:6, 1:6);
    % M_dyn_prnt(4:6, 6 + idx_prnt) = M_dyn_prnt(4:6, 6 + idx_prnt) + M_dyn_child(4:6, 6 + idx_child);
    % C_dyn_prnt(4:6, :) = C_dyn_prnt(4:6, :) + C_dyn_child(4:6, :);
    % G_dyn_prnt(4:6, :) = G_dyn_prnt(4:6, :) + G_dyn_child(4:6, :);


    M_dyn_prnt(1:6, 1:6) = M_dyn_prnt(1:6, 1:6) + M_dyn_child(1:6, 1:6);
    M_dyn_prnt(1:6, 6 + idx_prnt) = M_dyn_prnt(1:6, 6 + idx_prnt) + M_dyn_child(1:6, 6 + idx_child);
    C_dyn_prnt(1:6, :) = C_dyn_prnt(1:6, :) + C_dyn_child(1:6, :);
    G_dyn_prnt(1:6, :) = G_dyn_prnt(1:6, :) + G_dyn_child(1:6, :);

    
    r_o_rel_oPrnt = R_sphr*r_o_rel_oPrnt_fSphr;
    M_dyn_prnt(4:6, 1:6) = M_dyn_prnt(4:6, 1:6) + utils.T1_fun(r_o_rel_oPrnt)*M_dyn_child(1:3, 1:6);
    M_dyn_prnt(4:6, 6 + idx_prnt) = M_dyn_prnt(4:6, 6 + idx_prnt) + utils.T1_fun(r_o_rel_oPrnt)*M_dyn_child(1:3, 6 + idx_child);
    C_dyn_prnt(4:6, :) = C_dyn_prnt(4:6, :) + utils.T1_fun(r_o_rel_oPrnt)*C_dyn_child(1:3, :);
    G_dyn_prnt(4:6, :) = G_dyn_prnt(4:6, :) + utils.T1_fun(r_o_rel_oPrnt)*G_dyn_child(1:3, :);       
end

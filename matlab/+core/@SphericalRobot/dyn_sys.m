function [xdot_sys] = dyn_sys(obj, t, x_sys, params, config, opt)
    arguments
        obj
        t 
        x_sys 
        params 
        config 
        opt.iStep = [] 
    end
    n = params.sys.plant.n;
    np = params.sys.plant.np;
    nv = params.sys.plant.nv;

    % persistent temp_step
    % if isempty(temp_step) || t == 0
    %     temp_step = 1;
    % else
    %     temp_step = temp_step + 1;
    % end
    x_plant = x_sys(1:n, 1);
    x_ctrl = x_sys(n + 1:end, 1);

    %% Plant Dynamics
    [...
        M_dyn, C_dyn, G_dyn, F_dyn, ...
        M_dyn_min, C_dyn_min, G_dyn_min, F_dyn_min, ...    
        M_dyn_aug, C_dyn_aug, G_dyn_aug, F_dyn_aug, ...
         ~, ~, ~, ~, ...
    M_dyn_sHndl_arr, C_dyn_sHndl_arr, G_dyn_sHndl_arr, F_dyn_sHndl_arr, K_dyn_sHndl_arr, D_dyn_sHndl_arr, ...
    M_dyn_dHndl1_arr, C_dyn_dHndl1_arr, G_dyn_dHndl1_arr, F_dyn_dHndl1_arr, K_dyn_dHndl1_arr, D_dyn_dHndl1_arr,...
    M_dyn_dHndl2_arr, C_dyn_dHndl2_arr, G_dyn_dHndl2_arr, F_dyn_dHndl2_arr, K_dyn_dHndl2_arr, D_dyn_dHndl2_arr ...
    ] = dyn_plant(x_plant, params, config);


    %% Controller
    [p_trck_ref, v_trck_ref, a_trck_ref] = gen_kin_tar_ref(t, params);

    [u_act, xdot_ctrl, ...
     z1, z2, s, ubar1, ubar1dot,...
     V, Vdot, z1dot, z2dot, sdot,...
     p_plant_des,  v_plant_des,  a_plant_des,...
    linKin_cMech_rel_oSphr, rotKin_cMech_rel_oSphr, ...
    linKin_cMech_rel_oSphr_des, rotKin_cMech_rel_oSphr_des, ...
    linKin_cPend_rel_oSphr, rotKin_cPend_rel_oSphr, ...
    linKin_cPend_rel_oSphr_des, rotKin_cPend_rel_oSphr_des]  = controller(...
            t, x_plant, x_ctrl,  ...
            p_trck_ref, v_trck_ref, a_trck_ref, ...
            params, config, false);

    
    %% State-Space Equations
    r_oSphr = x_plant(1:3, :);
    quat_sphr = x_plant(4:7, :);
    quat_sphr = quat_sphr/norm(quat_sphr);
    theta_hjnt = x_plant(7 + 1:7 + params.robot.nHndl);

    v_oSphr = x_plant(np + 1:np + 3, :);
    omega_sphr = x_plant(np + 4:np + 6, :);
    omega_hjnt = x_plant(np + 7:end, :);

    R_sphr = rotation.quat2rotm(quat_sphr');

    if config.sol.baseSurfaceContact == core.contact.enums.SurfaceContactType.IdealRotation
        r_cntct_rel_oSphr = [0; 0; -params.robot.sphr.rad];
        xdot_min = M_dyn_min\(F_dyn_min*u_act - C_dyn_min - G_dyn_min);

        xdot_plant = [
            v_oSphr;
            0.5*rotation.quat_vec2mat([0; omega_sphr])*quat_sphr;
            omega_hjnt;
            utils.T1_fun(r_cntct_rel_oSphr)*xdot_min(1:3);
            xdot_min;
            ];       
    else
        [Fn_cntc, Ff_cntc, ~,...
        cntc_sig, d_pen, vn_cntc, vt_cntc, ~,...
        Fn_cntc_mag, Ff_cntc_mag] = dyn_cntc(r_oSphr, v_oSphr, omega_sphr, params);      
        F_cntc_fGlbl = [
            Ff_cntc;
            Fn_cntc
            ];
        xdot_plant = [
            v_oSphr;
            0.5*rotation.quat_vec2mat([0; omega_sphr])*quat_sphr;
            omega_hjnt
            M_dyn\(- M_dyn_aug(1:nv, nv + 1:nv + 3)*F_cntc_fGlbl + F_dyn*u_act - C_dyn - G_dyn);
            ];        
    end

    xdot_sys = [
       xdot_plant
       xdot_ctrl
        ];

    
    a_oSphr = xdot_plant(np + 1:np + 3, :, :);
    alpha_sphr = xdot_plant(np + 4:np + 6, :);
    alpha_hjnt = xdot_plant(np + 7:end, :);

    if opt.iStep
        iStep = opt.iStep;
        
        obj.simdata_.ode.sen.sphr.dof.lin.kin.pos(iStep, :) = r_oSphr';
        obj.simdata_.ode.sen.sphr.dof.lin.kin.vel(iStep, :) = v_oSphr';
        obj.simdata_.ode.sen.sphr.dof.lin.kin.acc(iStep, :) = a_oSphr';
        
        obj.simdata_.ode.sen.sphr.dof.rot.kin.quat(iStep, :) = quat_sphr';
        obj.simdata_.ode.sen.sphr.dof.rot.kin.omega(iStep, :) = omega_sphr';
        obj.simdata_.ode.sen.sphr.dof.rot.kin.alpha(iStep, :) = alpha_sphr';
        
        if config.sol.baseSurfaceContact == core.contact.enums.SurfaceContactType.IdealRotation
            x_eq_aug = [
                a_oSphr;
                alpha_sphr;
                alpha_hjnt;
                ];
             obj.simdata_.ode.sen.sphr.dof.lin.con.frc(iStep, :) = G_dyn_aug(1:3) + C_dyn_aug(1:3) - F_dyn_aug(1:3, :)*u_act ...
                + M_dyn_aug(1:3, 1:nv)*x_eq_aug(1:nv, :);

            obj.simdata_.ode.sen.contactBlock.baseSurface.ContactSignal(iStep, :) = 0;
            obj.simdata_.ode.sen.contactBlock.baseSurface.PenetrationDepth(iStep, :) = 0;
            obj.simdata_.ode.sen.contactBlock.baseSurface.NormalVelocity(iStep, :) = 0;  
            obj.simdata_.ode.sen.contactBlock.baseSurface.TangentialVelocity(iStep, :) = zeros(2, 1)';
            obj.simdata_.ode.sen.contactBlock.baseSurface.NormalForceMagnitude(iStep, :) = 0;
            obj.simdata_.ode.sen.contactBlock.baseSurface.FrictionalForceMagnitude(iStep, :) = 0;

        else
            obj.simdata_.ode.sen.sphr.dof.lin.con.frc(iStep, :) = zeros(3, 1)';

            obj.simdata_.ode.sen.contactBlock.baseSurface.ContactSignal(iStep) = cntc_sig;
            obj.simdata_.ode.sen.contactBlock.baseSurface.PenetrationDepth(iStep, :) = d_pen';
            obj.simdata_.ode.sen.contactBlock.baseSurface.NormalVelocity(iStep, :) = vn_cntc';  
            obj.simdata_.ode.sen.contactBlock.baseSurface.TangentialVelocity(iStep, :) = vt_cntc';
            obj.simdata_.ode.sen.contactBlock.baseSurface.NormalForceMagnitude(iStep, :) = Fn_cntc_mag';
            obj.simdata_.ode.sen.contactBlock.baseSurface.FrictionalForceMagnitude(iStep, :) = Ff_cntc_mag';  
        end

        for iHndl = 1:params.robot.nHndl
            obj.simdata_.ode.sen.hndl(iHndl).dof.kin.pos(iStep, :) = theta_hjnt(iHndl);
            obj.simdata_.ode.sen.hndl(iHndl).dof.kin.vel(iStep, :) = omega_hjnt(iHndl);
            obj.simdata_.ode.sen.hndl(iHndl).dof.kin.acc(iStep, :) = alpha_hjnt(iHndl);
            obj.simdata_.ode.sen.hndl(iHndl).dof.act(iStep, :) = u_act(iHndl);
        end
    
        obj.simdata_.ode.sen.plant.x(iStep, :) = x_plant';
        obj.simdata_.ode.sen.plant.xdot(iStep, :) = xdot_plant';

        obj.simdata_.ode.sen.ctrl.x(iStep, :) =  x_ctrl';
        obj.simdata_.ode.sen.ctrl.xdot(iStep, :) = xdot_ctrl';
        obj.simdata_.ode.sen.ctrl.z1(iStep, :) = z1';
        obj.simdata_.ode.sen.ctrl.z2(iStep, :) = z2';
        obj.simdata_.ode.sen.ctrl.s(iStep, :) = s';
        obj.simdata_.ode.sen.ctrl.ubar1(iStep, :) = ubar1';
        obj.simdata_.ode.sen.ctrl.ubar1dot(iStep, :) = ubar1dot';


        obj.simdata_.ode.sen.ctrl.V(iStep, :) = V';
        obj.simdata_.ode.sen.ctrl.Vdot(iStep, :) = Vdot';
        obj.simdata_.ode.sen.ctrl.z1dot(iStep, :) = z1dot'; 
        obj.simdata_.ode.sen.ctrl.z2dot(iStep, :) = z2dot'; 
        obj.simdata_.ode.sen.ctrl.sdot(iStep, :) = sdot'; 


        obj.simdata_.ode.sen.ctrl.u_act(iStep, :) = u_act';

        obj.simdata_.ode.sen.ctrl.p_trck_ref(iStep, :) = p_trck_ref';
        obj.simdata_.ode.sen.ctrl.v_trck_ref(iStep, :) = v_trck_ref';
        obj.simdata_.ode.sen.ctrl.a_trck_ref(iStep, :) = a_trck_ref';

       
        obj.simdata_.ode.sen.ctrl.p_plant_des(iStep, :) = p_plant_des';
        obj.simdata_.ode.sen.ctrl.v_plant_des(iStep, :) = v_plant_des';
        obj.simdata_.ode.sen.ctrl.a_plant_des(iStep, :) = a_plant_des';



        obj.simdata_.ode.sen.ctrl.linKin_cMech_rel_oSphr(:, :, iStep) = linKin_cMech_rel_oSphr;
        obj.simdata_.ode.sen.ctrl.rotKin_cMech_rel_oSphr(:, :, iStep) = rotKin_cMech_rel_oSphr;
        obj.simdata_.ode.sen.ctrl.linKin_cMech_rel_oSphr_des(:, :, iStep) = linKin_cMech_rel_oSphr_des;
        obj.simdata_.ode.sen.ctrl.rotKin_cMech_rel_oSphr_des(:, :, iStep) = rotKin_cMech_rel_oSphr_des;
        obj.simdata_.ode.sen.ctrl.linKin_cPend_rel_oSphr(:, :, iStep) = linKin_cPend_rel_oSphr;
        obj.simdata_.ode.sen.ctrl.rotKin_cPend_rel_oSphr(:, :, iStep) = rotKin_cPend_rel_oSphr;
        obj.simdata_.ode.sen.ctrl.linKin_cPend_rel_oSphr_des(:, :, iStep) = linKin_cPend_rel_oSphr_des;
        obj.simdata_.ode.sen.ctrl.rotKin_cPend_rel_oSphr_des(:, :, iStep) = rotKin_cPend_rel_oSphr_des;


        obj.simdata_.ode.sen.sys.x(iStep, :) = x_sys';
        obj.simdata_.ode.sen.sys.xdot(iStep, :) = xdot_sys';

        nShndl = params.robot.nShndl;
        nDhndl = params.robot.nDhndl;

        for iShndl = 1:nShndl
            hndl = params.robot.hndl(iShndl);
            R_base_rel_sphr = hndl.R_base_rel_prnt;
            R_base = R_sphr*R_base_rel_sphr;
        
            M_dyn_hndl = M_dyn_sHndl_arr(:, :, iShndl);
            C_dyn_hndl = C_dyn_sHndl_arr(:, :, iShndl);
            G_dyn_hndl = G_dyn_sHndl_arr(:, :, iShndl);
            F_dyn_hndl = F_dyn_sHndl_arr(:, :, iShndl);
            K_dyn_hndl = K_dyn_sHndl_arr(:, :, iShndl);
            D_dyn_hndl = D_dyn_sHndl_arr(:, :, iShndl);


            x_eq_hndl = [
                a_oSphr;
                alpha_sphr;
                alpha_hjnt(iShndl);
            ];
            E_dyn_hndl = M_dyn_hndl*x_eq_hndl + C_dyn_hndl + G_dyn_hndl ...
                + K_dyn_hndl + D_dyn_hndl - F_dyn_hndl*u_act(iShndl);

            obj.simdata_.ode.sen.hndl(iShndl).dof.con.frc(iStep, :) = (R_base'*E_dyn_hndl(1:3, :))';
            obj.simdata_.ode.sen.hndl(iShndl).dof.con.trq(iStep, :) = (R_base'*E_dyn_hndl(4:6, :))';
        end
        for iDhndl = 1:nDhndl
            idx1 = nShndl + 2*iDhndl - 1;
            idx2 = nShndl + 2*iDhndl;
            idx = idx1:idx2;
            if params.robot.hndl(idx1).child ~= idx2
                error("Internal Error")
            end    
    
            hndl1 = params.robot.hndl(idx1);
            hndl2 = params.robot.hndl(idx2);

            theta_hjnt1 = theta_hjnt(idx1);
        
            R_base1_rel_sphr = hndl1.R_base_rel_prnt;
            R_base1 = R_sphr*R_base1_rel_sphr;
            R_hndl1_rel_base1 = rotation.Rx(theta_hjnt1);
            R_hndl1_rel_sphr = R_base1_rel_sphr*R_hndl1_rel_base1;
            R_hndl1 = R_sphr*R_hndl1_rel_sphr;
            R_base2_rel_hndl1 = hndl2.R_base_rel_prnt;
            R_base2 = R_hndl1*R_base2_rel_hndl1;
            R_base2_rel_base1 = R_hndl1_rel_base1*R_base2_rel_hndl1;
            R_base2_rel_sphr = R_base1_rel_sphr*R_base2_rel_base1;
          

            x_eq_hndl1 = [
                a_oSphr;
                alpha_sphr;
                alpha_hjnt(idx);
            ];

            M_dyn_hndl1 = M_dyn_dHndl1_arr(:, :, iDhndl);
            C_dyn_hndl1 = C_dyn_dHndl1_arr(:, :, iDhndl);
            G_dyn_hndl1 = G_dyn_dHndl1_arr(:, :, iDhndl);
            F_dyn_hndl1 = F_dyn_dHndl1_arr(:, :, iDhndl);
            K_dyn_hndl1 = K_dyn_dHndl1_arr(:, :, iDhndl);
            D_dyn_hndl1 = D_dyn_dHndl1_arr(:, :, iDhndl);

            E_dyn_hndl1 = M_dyn_hndl1*x_eq_hndl1 + C_dyn_hndl1 + G_dyn_hndl1 ...
                + K_dyn_hndl1 + D_dyn_hndl1 - F_dyn_hndl1*u_act(idx1);

            obj.simdata_.ode.sen.hndl(idx1).dof.con.frc(iStep, :) = (R_base1'*E_dyn_hndl1(1:3, :))';
            obj.simdata_.ode.sen.hndl(idx1).dof.con.trq(iStep, :) = (R_base1'*E_dyn_hndl1(4:6, :))';




            x_eq_hndl2 = [
                a_oSphr;
                alpha_sphr;
                alpha_hjnt(idx);
            ];

            M_dyn_dHndl2 = M_dyn_dHndl2_arr(:, :, iDhndl);
            C_dyn_dHndl2 = C_dyn_dHndl2_arr(:, :, iDhndl);
            G_dyn_dHndl2 = G_dyn_dHndl2_arr(:, :, iDhndl);
            F_dyn_dHndl2 = F_dyn_dHndl2_arr(:, :, iDhndl);
            K_dyn_dHndl2 = K_dyn_dHndl2_arr(:, :, iDhndl);
            D_dyn_dHndl2 = D_dyn_dHndl2_arr(:, :, iDhndl);

            E_dyn_hndl2 = M_dyn_dHndl2*x_eq_hndl2 + C_dyn_dHndl2 + G_dyn_dHndl2 ...
                + K_dyn_dHndl2 + D_dyn_dHndl2 - F_dyn_dHndl2*u_act(idx2);

            obj.simdata_.ode.sen.hndl(idx2).dof.con.frc(iStep, :) = (R_base2'*E_dyn_hndl2(1:3, :))';
            obj.simdata_.ode.sen.hndl(idx2).dof.con.trq(iStep, :) = (R_base2'*E_dyn_hndl2(4:6, :))';

        end
           
    
        % R_sphr = rotation.quat2rotm(quat_sphr');
        % E_dyn_sphr_sim = [
        %     F_cntc_fGlbl;
        %     R_sphr'*cross(r_cntc_rel_oSphr_fGlbl, F_cntc_fGlbl) 
        %     ];
        % x_eq_sphr = [
        %     a_oSphr_fGlbl_sim;
        %     alpha_sphr_fSphr_sim;
        %     alpha_hjnt_sim;
        % ];
        % 
        % E_dyn_sphr = M_dyn_sphr*x_eq_sphr + C_dyn_sphr + G_dyn_sphr - F_dyn_sphr*u;
        % 
        % eq_sphr_err = E_dyn_sphr - E_dyn_sphr_sim;
        % 
        % logger.(target).dyn_eq_sphr.update_err(eq_sphr_err, iStep);


    end

end

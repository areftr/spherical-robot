function evaluate_step(obj, target_list, iStep)
    params = obj.params;
    logger = obj.vldlog_;
    config = obj.config;
    if obj.is_simulated_by_simscape
        sen_simscape = obj.simdata_simscape.sen;
        pro_simscape = obj.simdata_simscape.pro;
    end
    
    if obj.is_simulated_by_ode
        sen_ode = obj.simdata_ode.sen;
        pro_ode = obj.simdata_ode.pro;
    end
    

    for iTarget = 1:length(target_list)
        target = target_list(iTarget);
        switch target
            case "Cntc_SimscapeVsAnalytic"
                check_contact_model(target, sen_simscape, params);
            case "Kin_SimscapeVsAnalytic"
                check_kinematic_model(target, sen_simscape, pro_simscape, params, config);                
            case "CtrlKin_SimscapeVsAnalytic"
                check_ctrl_kinematic(target, sen_simscape, pro_simscape, config);                
            case "Dyn_SimscapeVsAnalytic"
                check_dynamic_model(target, sen_simscape, pro_simscape.cntc.F_cntc(iStep, :)', pro_simscape.cntc.r_cntc_rel_oSphr(iStep, :)');
            case "Cntc_OdeVsAnalytic"
                check_contact_model(target, sen_ode, params);
            case "Kin_OdeVsAnalytic"
            case "CtrlKin_OdeVsAnalytic"
                check_ctrl_kinematic(target, sen_ode, pro_ode, config);                 
            case "Dyn_OdeVsAnalytic"
                check_dynamic_model(target, sen_ode, pro_ode.cntc.F_cntc(iStep, :)', pro_ode.cntc.r_cntc_rel_oSphr(iStep, :)');                
            case "Simulators"
                check_simulator_states(target, sen_simscape, pro_simscape, sen_ode, pro_ode, config);
            otherwise
                error("Internal Error")
        end 
    end


    function check_kinematic_model(target, sen, pro, params, config)
        logger.(target).r_cSphr.update_data( ...
            sen.sphr.com.lin.pos(iStep, :)', pro.r_cSphr(iStep, :)', iStep);
        logger.(target).v_cSphr.update_data( ...
            sen.sphr.com.lin.vel(iStep, :)', pro.v_cSphr(iStep, :)', iStep);
        logger.(target).a_cSphr.update_data( ...
            sen.sphr.com.lin.acc(iStep, :)' , pro.a_cSphr(iStep, :)', iStep);   

        for iHndl = 1:params.robot.nHndl
            logger.(target).r_cHndl(iHndl).update_data( ...
                sen.hndl(iHndl).com.lin.pos(iStep, :)', ...
                pro.hndl(iHndl).com.kin.lin.pos(iStep, :)', iStep);
            logger.(target).v_cHndl(iHndl).update_data( ...
                sen.hndl(iHndl).com.lin.vel(iStep, :)', ...
                pro.hndl(iHndl).com.kin.lin.vel(iStep, :)', iStep);
            logger.(target).a_cHndl(iHndl).update_data( ...
                sen.hndl(iHndl).com.lin.acc(iStep, :)', ...
                pro.hndl(iHndl).com.kin.lin.acc(iStep, :)', iStep);
            logger.(target).omega_hndl(iHndl).update_data( ...
                sen.hndl(iHndl).com.rot.omega(iStep, :)', ...
                pro.hndl(iHndl).com.kin.rot.omega(iStep, :)', iStep);
            logger.(target).alpha_hndl(iHndl).update_data( ...
                sen.hndl(iHndl).com.rot.alpha(iStep, :)', ...
                pro.hndl(iHndl).com.kin.rot.alpha(iStep, :)', iStep);
        end

           
        logger.(target).r_cTotl_rel_oSphr.update_data( ...
            sen.plant.y(iStep, 1:3)', pro.r_cTot_rel_oSphr(iStep, :)', iStep);
        logger.(target).v_cTotl_rel_oSphr.update_data( ...
            sen.plant.y(iStep, 4:6)', pro.v_cTot_rel_oSphr(iStep, :)', iStep);
        logger.(target).a_cTotl_rel_oSphr.update_data( ...
            sen.plant.y(iStep, 7:9)', pro.a_cTot_rel_oSphr(iStep, :)', iStep); 

        if config.ctrl.mode == "PendComTracker"
            r_oSphr_sen = sen.sphr.dof.lin.kin.pos(iStep, :)';
            v_oSphr_sen = sen.sphr.dof.lin.kin.vel(iStep, :)';
            a_oSphr_sen = sen.sphr.dof.lin.kin.acc(iStep, :)';
    
            r_cEnd_rel_oSphr = sen.hndl(2).com.lin.pos(iStep, :)' - r_oSphr_sen;
            v_cEnd_rel_oSphr = sen.hndl(2).com.lin.vel(iStep, :)' - v_oSphr_sen;
            a_cEnd_rel_oSphr = sen.hndl(2).com.lin.acc(iStep, :)' - a_oSphr_sen;
    
            logger.(target).r_cEnd_rel_oSphr.update_data( ...
                r_cEnd_rel_oSphr, pro.r_cEnd_rel_oSphr(iStep, :)', iStep);
            logger.(target).v_cEnd_rel_oSphr.update_data( ...
                v_cEnd_rel_oSphr, pro.v_cEnd_rel_oSphr(iStep, :)', iStep);
            logger.(target).a_cEnd_rel_oSphr.update_data( ...
                a_cEnd_rel_oSphr, pro.a_cEnd_rel_oSphr(iStep, :)', iStep);
        end
    end


    function check_ctrl_kinematic(target, sen, pro, config)
        if config.ctrl.is_active
            if obj.config.ctrl.mode == "PendComTracker" || obj.config.ctrl.mode == "MechComTracker"
                logger.(target).r_cTotl_rel_oSphr.update_data( ...
                    sen.ctrl.linKin_cMech_rel_oSphr(:, 1, iStep), pro.r_cTot_rel_oSphr(iStep, :)', iStep);
                logger.(target).v_cTotl_rel_oSphr.update_data( ...
                    sen.ctrl.linKin_cMech_rel_oSphr(:, 2, iStep), pro.v_cTot_rel_oSphr(iStep, :)', iStep);
                if obj.config.ctrl.mode == "MechComTracker"
                    logger.(target).a_cTotl_rel_oSphr.update_data( ...
                        sen.ctrl.linKin_cMech_rel_oSphr(:, 3, iStep), pro.a_cTot_rel_oSphr(iStep, :)', iStep);
                elseif config.ctrl.mode == "PendComTracker"
                    logger.(target).r_cEnd_rel_oSphr.update_data( ...
                        sen.ctrl.linKin_cPend_rel_oSphr(:, 1, iStep), pro.r_cEnd_rel_oSphr(iStep, :)', iStep);
                    logger.(target).v_cEnd_rel_oSphr.update_data( ...
                        sen.ctrl.linKin_cPend_rel_oSphr(:, 2, iStep), pro.v_cEnd_rel_oSphr(iStep, :)', iStep);
                    logger.(target).a_cEnd_rel_oSphr.update_data( ...
                        sen.ctrl.linKin_cPend_rel_oSphr(:, 3, iStep), pro.a_cEnd_rel_oSphr(iStep, :)', iStep);
                end
            end
        end

            % r_cTotl_rel_oSphr = sen.plant.y(iStep, 1:3)';
            % v_cTotl_rel_oSphr = sen.plant.y(iStep, 4:6)';
            % a_cTotl_rel_oSphr = sen.plant.y(iStep, 7:9)';
            % 
            % r_oSphr = sen.sphr.dof.lin.kin.pos(iStep, :)';
            % v_oSphr = sen.sphr.dof.lin.kin.vel(iStep, :)';
            % a_oSphr = sen.sphr.dof.lin.kin.acc(iStep, :)';
            % 
            % r_cEnd_rel_oSphr = sen.hndl(2).com.lin.pos(iStep, :)' - r_oSphr;
            % v_cEnd_rel_oSphr = sen.hndl(2).com.lin.vel(iStep, :)' - v_oSphr;
            % a_cEnd_rel_oSphr = sen.hndl(2).com.lin.acc(iStep, :)' - a_oSphr;
            % 
            % logger.(target).r_cTotl_rel_oSphr.update_data( ...
            %     r_cTotl_rel_oSphr, sen.ctrl.r_cTotl_rel_oSphr(iStep, :)', iStep);
            % 
            % logger.(target).v_cTotl_rel_oSphr.update_data( ...
            %     v_cTotl_rel_oSphr, sen.ctrl.v_cTotl_rel_oSphr(iStep, :)', iStep);
            % logger.(target).a_cTotl_rel_oSphr.update_data( ...
            %     a_cTotl_rel_oSphr, sen.ctrl.a_cTotl_rel_oSphr(iStep, :)', iStep);            
            % 
            % logger.(target).r_cEnd_rel_oSphr.update_data( ...
            %     r_cEnd_rel_oSphr, sen.ctrl.r_cEnd_rel_oSphr(iStep, :)', iStep);
            % logger.(target).v_cEnd_rel_oSphr.update_data( ...
            %     v_cEnd_rel_oSphr, sen.ctrl.v_cEnd_rel_oSphr(iStep, :)', iStep);
            % logger.(target).a_cEnd_rel_oSphr.update_data( ...
            %     a_cEnd_rel_oSphr, sen.ctrl.a_cEnd_rel_oSphr(iStep, :)', iStep); 
      end

    function check_dynamic_model(target, sen, F_cntc, r_cntc_rel_oSphr)
        % 
        % n = params.sys.plant.n;
        % nu = params.sys.plant.nu;
        % np = params.sys.plant.np;
        nv = params.sys.plant.nv;
        nHndl = params.robot.nHndl;
        x_plant = sen.plant.x(iStep, :)';
        % r_oSphr = x_plant(1:3, :);
        quat_sphr = x_plant(4:7, :);
        R_sphr = rotation.quat2rotm(quat_sphr');
        theta_hjnt = x_plant(7 + 1:7 + nHndl);
        
        % v_oSphr = x(np + 1:np + 3, :);
        % omega_sphr_fSphr = x_plant(np + 4:np + 6, :);
        % omega_hjnt = x_plant(np + 7:end, :);
    
    
        [...
            M_dyn, C_dyn, G_dyn, F_dyn, ...
            M_dyn_min, C_dyn_min, G_dyn_min, F_dyn_min, ...    
            M_dyn_aug, C_dyn_aug, G_dyn_aug, F_dyn_aug, ...
            M_dyn_sphr, C_dyn_sphr, G_dyn_sphr, F_dyn_sphr, ...
            M_dyn_sHndl_arr, C_dyn_sHndl_arr, G_dyn_sHndl_arr, F_dyn_sHndl_arr, K_dyn_sHndl_arr, D_dyn_sHndl_arr, ...
            M_dyn_dHndl1_arr, C_dyn_dHndl1_arr, G_dyn_dHndl1_arr, F_dyn_dHndl1_arr, K_dyn_dHndl1_arr, D_dyn_dHndl1_arr,...
            M_dyn_dHndl2_arr, C_dyn_dHndl2_arr, G_dyn_dHndl2_arr, F_dyn_dHndl2_arr, K_dyn_dHndl2_arr, D_dyn_dHndl2_arr] = ...
        dyn_plant(x_plant, obj.params, obj.config);
        

        
        % Augmented Dynamic Equation
        E_dyn_aug_sim = zeros(nv + 3, 1);
        if obj.config.sol.baseSurfaceContact == "IdealRotation"
        else    
            E_dyn_aug_sim(nv + 1:nv + 3, 1) = F_cntc;
        end   
    
        a_oSphr_sim = sen.sphr.dof.lin.kin.acc(iStep, :)';
        alpha_sphr_sim = sen.sphr.dof.rot.kin.alpha(iStep, :)';
        alpha_hjnt_sim = zeros(params.robot.nHndl, 1);

        u = zeros(params.robot.nHndl, 1);

        for iHndl = 1:params.robot.nHndl
            alpha_hjnt_sim(iHndl) = sen.hndl(iHndl).dof.kin.acc(iStep, :)';
            u(iHndl) = sen.hndl(iHndl).dof.act(iStep, :)';
        end
    
        % Augmented Dynamic Equation
        x_eq_aug = [
            a_oSphr_sim;
            alpha_sphr_sim
            alpha_hjnt_sim;
            F_cntc;
            ];
        E_dyn_aug = M_dyn_aug*x_eq_aug + C_dyn_aug + G_dyn_aug - F_dyn_aug*u;
        eq_err_aug = E_dyn_aug_sim - E_dyn_aug;
        logger.(target).dyn_eq_aug.update_err(eq_err_aug, iStep);
    
        % Constrained Dynamic Equation
        if obj.config.sol.baseSurfaceContact == "IdealRotation"
            x_eq_min = [...
                % alpha_sphr_fSphr_sim;
                alpha_sphr_sim;
                alpha_hjnt_sim;
                ];
        
            B_eq_min = F_dyn_min*u - (C_dyn_min + G_dyn_min);
            eq_err_min = M_dyn_min*x_eq_min - B_eq_min;
            logger.(target).dyn_eq_min.update_err(eq_err_min, iStep);
        
        
            F_cntc_anly = G_dyn_aug(1:3) + C_dyn_aug(1:3) - F_dyn_aug(1:3, :)*u ...
                + M_dyn_aug(1:3, 1:nv)*x_eq_aug(1:nv, :);
    
            logger.(target).F_cntc.update_data(F_cntc, F_cntc_anly, iStep)
        end
        
        % Dynamic Equation
        E_dyn = zeros(nv, 1);
        if obj.config.sol.baseSurfaceContact == "IdealRotation"        
        else    
            E_dyn = - M_dyn_aug(1:nv, nv + 1: nv + 3)*F_cntc;
        end
    
        x_eq = [
            a_oSphr_sim;
            % alpha_sphr_fSphr_sim;
            alpha_sphr_sim;
            alpha_hjnt_sim;
            ];
        eq_err = E_dyn + F_dyn*u - (C_dyn + G_dyn) - M_dyn*x_eq;
    
        logger.(target).dyn_eq.update_err(eq_err, iStep);
        
    
        % Handles

        % nHndl = params.robot.nHndl;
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

            E_dyn_hndl_sim = [
                R_base*sen.hndl(iShndl).dof.con.frc(iStep, :)';
                R_base*sen.hndl(iShndl).dof.con.trq(iStep, :)';
                ];
            x_eq_hndl = [
                a_oSphr_sim;
                % alpha_sphr_fSphr_sim;
                alpha_sphr_sim;
                alpha_hjnt_sim(iShndl);
            ];
            E_dyn_hndl = M_dyn_hndl*x_eq_hndl + C_dyn_hndl + G_dyn_hndl ...
                + K_dyn_hndl + D_dyn_hndl - F_dyn_hndl*u(iShndl);
            eq_hndl_err = E_dyn_hndl - E_dyn_hndl_sim;
            logger.(target).dyn_eq_hndl(iShndl).update_err(eq_hndl_err, iStep);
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



            E_dyn_hndl1_sim = [
                R_base1*sen.hndl(idx1).dof.con.frc(iStep, :)';
                R_base1*sen.hndl(idx1).dof.con.trq(iStep, :)';
                ];             

            x_eq_hndl1 = [
                a_oSphr_sim;
                alpha_sphr_sim;
                alpha_hjnt_sim(idx);
            ];

            M_dyn_hndl1 = M_dyn_dHndl1_arr(:, :, iDhndl);
            C_dyn_hndl1 = C_dyn_dHndl1_arr(:, :, iDhndl);
            G_dyn_hndl1 = G_dyn_dHndl1_arr(:, :, iDhndl);
            F_dyn_hndl1 = F_dyn_dHndl1_arr(:, :, iDhndl);
            K_dyn_hndl1 = K_dyn_dHndl1_arr(:, :, iDhndl);
            D_dyn_hndl1 = D_dyn_dHndl1_arr(:, :, iDhndl);

            E_dyn_hndl1 = M_dyn_hndl1*x_eq_hndl1 + C_dyn_hndl1 + G_dyn_hndl1 ...
                + K_dyn_hndl1 + D_dyn_hndl1 - F_dyn_hndl1*u(idx1);
            eq_hndl1_err = E_dyn_hndl1 - E_dyn_hndl1_sim;            
           logger.(target).dyn_eq_hndl(idx1).update_err(eq_hndl1_err, iStep);



            E_dyn_hndl2_sim = [
                R_base2*sen.hndl(idx2).dof.con.frc(iStep, :)';
                R_base2*sen.hndl(idx2).dof.con.trq(iStep, :)';
                ];
            x_eq_hndl2 = [
                a_oSphr_sim;
                alpha_sphr_sim;
                alpha_hjnt_sim(idx);
            ];

            M_dyn_dHndl2 = M_dyn_dHndl2_arr(:, :, iDhndl);
            C_dyn_dHndl2 = C_dyn_dHndl2_arr(:, :, iDhndl);
            G_dyn_dHndl2 = G_dyn_dHndl2_arr(:, :, iDhndl);
            F_dyn_dHndl2 = F_dyn_dHndl2_arr(:, :, iDhndl);
            K_dyn_dHndl2 = K_dyn_dHndl2_arr(:, :, iDhndl);
            D_dyn_dHndl2 = D_dyn_dHndl2_arr(:, :, iDhndl);

            E_dyn_hndl2 = M_dyn_dHndl2*x_eq_hndl2 + C_dyn_dHndl2 + G_dyn_dHndl2 ...
                + K_dyn_dHndl2 + D_dyn_dHndl2 - F_dyn_dHndl2*u(idx2);
            eq_hndl2_err = E_dyn_hndl2 - E_dyn_hndl2_sim;                   
           logger.(target).dyn_eq_hndl(idx2).update_err(eq_hndl2_err, iStep);
        end
           
    
        E_dyn_sphr_sim = [
            F_cntc;
            cross(r_cntc_rel_oSphr, F_cntc) 
            ];
        x_eq_sphr = [
            a_oSphr_sim;
            % alpha_sphr_fSphr_sim;
            alpha_sphr_sim;
            alpha_hjnt_sim;
        ];

        E_dyn_sphr = M_dyn_sphr*x_eq_sphr + C_dyn_sphr + G_dyn_sphr - F_dyn_sphr*u;

        eq_sphr_err = E_dyn_sphr - E_dyn_sphr_sim;
   
        logger.(target).dyn_eq_sphr.update_err(eq_sphr_err, iStep);
    end

    function check_contact_model(target, sen, params)
      if obj.config.sol.baseSurfaceContact ~= "IdealRotation"
        % Simulation
        cntc_sig_sim = sen.contactBlock.baseSurface.ContactSignal(iStep);
        d_pen_sim = sen.contactBlock.baseSurface.PenetrationDepth(iStep, :)';
        vn_cntc_sim = sen.contactBlock.baseSurface.NormalVelocity(iStep, :)';  
        vt_cntc_sim = sen.contactBlock.baseSurface.TangentialVelocity(iStep, :)';
        Fn_cntc_sim = sen.contactBlock.baseSurface.NormalForceMagnitude(iStep, :)';
        Ff_cntc_mag_sim = sen.contactBlock.baseSurface.FrictionalForceMagnitude(iStep, :)';
        Ff_cntc_sim = core.contact.proj_ff(Ff_cntc_mag_sim, vt_cntc_sim);
        F_cntc_sim = [
            Ff_cntc_sim;
            Fn_cntc_sim
            ];

        if norm(Fn_cntc_sim) > eps
            mu_eff_sim = Ff_cntc_mag_sim/Fn_cntc_sim;
        else
            mu_eff_sim = 0;
        end

        %Analytic
        np = params.sys.plant.np;
        x_plant = sen.plant.x(iStep, :)';
        r_oSphr = x_plant(1:3, :);
        % quat_sphr = x_plant(4:7, :);

        v_oSphr = x_plant(np + 1:np + 3, :);
        omega_sphr = x_plant(np + 4:np + 6, :);

        [Fn_cntc_anly, Ff_cntc_anly, ~, ...
         cntc_sig_anly, d_pen_anly, vn_cntc_anly, vt_cntc_anly, mu_eff_anly] = ...
         dyn_cntc(r_oSphr, v_oSphr, omega_sphr, params);
        F_cntc_anly = [
            Ff_cntc_anly;
            Fn_cntc_anly;
            ];
        if norm(Fn_cntc_anly) <=  eps
            mu_eff_anly = 0;
        end 

        if norm(Fn_cntc_sim) <=  eps
            mu_eff_sim = 0;
        end        

        logger.(target).cntc_sig.update_data(cntc_sig_sim, cntc_sig_anly, iStep);
        logger.(target).d_pen.update_data(d_pen_sim, d_pen_anly, iStep) 
        logger.(target).vn_cntc.update_data(vn_cntc_sim, vn_cntc_anly, iStep) 
        logger.(target).vt_cntc.update_data(vt_cntc_sim, vt_cntc_anly, iStep) 
        logger.(target).Fn_cntc.update_data(Fn_cntc_sim, Fn_cntc_anly, iStep)        
        logger.(target).Ff_cntc.update_data(Ff_cntc_sim, Ff_cntc_anly, iStep)
        logger.(target).F_cntc.update_data(F_cntc_sim, F_cntc_anly, iStep);
        logger.(target).mu_eff.update_data(mu_eff_sim, mu_eff_anly, iStep);
      end
    end
    function check_simulator_states(target, sen_simscape, pro_simscape, sen_ode, pro_ode, config)
        logger.(target).x_sys.update_data(sen_simscape.sys.x(iStep, :)', sen_ode.sys.x(iStep, :)', iStep);
        logger.(target).xdot_sys.update_data(sen_simscape.sys.xdot(iStep, :)', sen_ode.sys.xdot(iStep, :)', iStep);
        
        logger.(target).v_cntc.update_data(pro_simscape.cntc.v_cntc(iStep, :)', pro_ode.cntc.v_cntc(iStep, :)', iStep);
        logger.(target).Ff_cntc.update_data(pro_simscape.cntc.Ff_cntc(iStep, :)', pro_ode.cntc.Ff_cntc(iStep, :)', iStep);
        logger.(target).Fn_cntc.update_data(pro_simscape.cntc.Fn_cntc(iStep, :)', pro_ode.cntc.Fn_cntc(iStep, :)', iStep);
        logger.(target).F_cntc.update_data(pro_simscape.cntc.F_cntc(iStep, :)', pro_ode.cntc.F_cntc(iStep, :)', iStep);
        logger.(target).mu_eff.update_data(pro_simscape.cntc.mu_eff(iStep, :)', pro_ode.cntc.mu_eff(iStep, :)', iStep);

        if config.ctrl.is_active
            logger.(target).z1.update_data(sen_simscape.ctrl.z1(iStep, :)', sen_ode.ctrl.z1(iStep, :)', iStep);
            logger.(target).z2.update_data(sen_simscape.ctrl.z2(iStep, :)', sen_ode.ctrl.z2(iStep, :)', iStep);
            logger.(target).s.update_data(sen_simscape.ctrl.s(iStep, :)', sen_ode.ctrl.s(iStep, :)', iStep);
            logger.(target).sdot.update_data(pro_simscape.sdot(iStep, :)', pro_ode.sdot(iStep, :)', iStep);    
            logger.(target).u_act.update_data(sen_simscape.ctrl.u_act(iStep, :)', sen_ode.ctrl.u_act(iStep, :)', iStep);
    
            if obj.config.ctrl.mode == "MechComTracker" || obj.config.ctrl.mode == "PendComTracker"
                logger.(target).r_cTotl_rel_oSphr.update_data(...
                    sen_simscape.ctrl.linKin_cMech_rel_oSphr(:, 1, iStep), ...
                    sen_ode.ctrl.linKin_cMech_rel_oSphr(:, 1, iStep), iStep);
                logger.(target).v_cTotl_rel_oSphr.update_data(...
                    sen_simscape.ctrl.linKin_cMech_rel_oSphr(:, 2, iStep), ...
                    sen_ode.ctrl.linKin_cMech_rel_oSphr(:, 2, iStep), iStep);
                if obj.config.ctrl.mode == "MechComTracker"
                    logger.(target).a_cTotl_rel_oSphr.update_data(...
                        sen_simscape.ctrl.linKin_cMech_rel_oSphr(:, 3, iStep), ...
                        sen_ode.ctrl.linKin_cMech_rel_oSphr(:, 3, iStep), iStep);
                elseif config.ctrl.mode == "PendComTracker"
                    logger.(target).r_cEnd_rel_oSphr.update_data(...
                        sen_simscape.ctrl.linKin_cPend_rel_oSphr(:, 1, iStep), ...
                        sen_ode.ctrl.linKin_cPend_rel_oSphr(:, 1, iStep), iStep);
                    logger.(target).v_cEnd_rel_oSphr.update_data(...
                        sen_simscape.ctrl.linKin_cPend_rel_oSphr(:, 2, iStep), ...
                        sen_ode.ctrl.linKin_cPend_rel_oSphr(:, 2, iStep), iStep);
                    logger.(target).a_cEnd_rel_oSphr.update_data(...
                        sen_simscape.ctrl.linKin_cPend_rel_oSphr(:, 3, iStep), ...
                        sen_ode.ctrl.linKin_cPend_rel_oSphr(:, 3, iStep), iStep);
                end
                
            end
        end
    end    

end


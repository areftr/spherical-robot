function process_simdata(obj, simulator)
arguments
    obj 
    simulator {mustBeMember(simulator, ["SIMSCAPE", "ODE"])}
end
    
    switch simulator
        case "ODE"
            simdata = obj.simdata("ode");
        case "SIMSCAPE"
            simdata = obj.simdata("simscape");
        otherwise
            error("Internal Error")
    end
    params = obj.params;    
    sen = simdata.sen;

    pro.R_sphr = zeros(3, 3, simdata.N);
    pro.omega_sphr = zeros(simdata.N, 3);
    pro.alpha_sphr = zeros(simdata.N, 3);

    pro.r_cSphr = zeros(simdata.N, 3);
    pro.v_cSphr = zeros(simdata.N, 3);
    pro.a_cSphr = zeros(simdata.N, 3);

    for iHndl = 1:params.robot.nHndl
        com.kin.lin.pos = zeros(simdata.N, 3);
        com.kin.lin.vel = zeros(simdata.N, 3);
        com.kin.lin.acc = zeros(simdata.N, 3);
        com.kin.rot.R = zeros(3, 3, simdata.N);
        com.kin.rot.omega = zeros(simdata.N, 3);
        com.kin.rot.alpha = zeros(simdata.N, 3);
        pro.hndl(iHndl).com = com;
    end
    
    pro.r_cTot_rel_oSphr = zeros(simdata.N, 3);
    pro.v_cTot_rel_oSphr = zeros(simdata.N, 3);
    pro.a_cTot_rel_oSphr = zeros(simdata.N, 3);
    % 
    % pro.r_cTot_rel_oSphr_des = zeros(simdata.N, 3);
    % pro.v_cTot_rel_oSphr_des = zeros(simdata.N, 3);
    % pro.a_cTot_rel_oSphr_des = zeros(simdata.N, 3);
    % 
    % pro.theta_cMech = zeros(simdata.N, 2);
    % pro.omega_cMech = zeros(simdata.N, 2);
    % pro.alpha_cMech = zeros(simdata.N, 2);
    % 
    % pro.theta_cMech_des = zeros(simdata.N, 2);
    % pro.omega_cMech_des = zeros(simdata.N, 2);
    % pro.alpha_cMech_des = zeros(simdata.N, 2);

    pro.r_cEnd_rel_oSphr = zeros(simdata.N, 3);
    pro.v_cEnd_rel_oSphr = zeros(simdata.N, 3);
    pro.a_cEnd_rel_oSphr = zeros(simdata.N, 3);    

    pro.cntc.r_cntc_rel_oSphr = zeros(simdata.N, 3);
    pro.cntc.r_cntc = zeros(simdata.N, 3);
    pro.cntc.v_cntc = zeros(simdata.N, 3);
    pro.cntc.cntc_sig = zeros(simdata.N, 1);
    pro.cntc.d_pen = zeros(simdata.N, 1);
    pro.cntc.vt_cntc = zeros(simdata.N, 2);
    pro.cntc.vt_cntc_mag = zeros(simdata.N, 1);
    pro.cntc.vn_cntc = zeros(simdata.N, 1);
    pro.cntc.Ff_cntc_mag = zeros(simdata.N, 1);
    pro.cntc.Fn_cntc_mag = zeros(simdata.N, 1);
    pro.cntc.Ff_cntc = zeros(simdata.N, 2);
    pro.cntc.Fn_cntc = zeros(simdata.N, 1);
    pro.cntc.F_cntc = zeros(simdata.N, 3);
    pro.cntc.mu_eff = zeros(simdata.N, 1);

    pro.r_oSphr_des = zeros(simdata.N, 3);
    pro.quat_sphr_des = zeros(simdata.N, 4);
    pro.theta_hjnt_des = zeros(simdata.N, params.robot.nHndl);
    pro.v_oSphr_des = zeros(simdata.N, 3);
    pro.omega_sphr_des_fSphr = zeros(simdata.N, 3);
    pro.omega_sphr_des = zeros(simdata.N, 3);
    pro.omega_hjnt_des = zeros(simdata.N, params.robot.nHndl);
    pro.a_oSphr_des = zeros(simdata.N, 3);
    pro.alpha_sphr_des_fSphr = zeros(simdata.N, 3);
    pro.alpha_sphr_des = zeros(simdata.N, 3);
    pro.alpha_hjnt_des = zeros(simdata.N, params.robot.nHndl);
    
    pro.sdot = zeros(simdata.N, params.ctrl.ns);
    pro.V = zeros(simdata.N, 1);
    pro.Vdot = zeros(simdata.N, 1);

    for iStep = 1:simdata.N
        % parameters
        np = params.sys.plant.np;
        nv = params.sys.plant.nv;
        nHndl = params.robot.nHndl;
        nShndl = params.robot.nShndl;
        nDhndl = params.robot.nDhndl;
        
        % states
        x = sen.plant.x(iStep, :)';
        r_oSphr = x(1:3, :);
        quat_sphr = x(4:7, :);
        theta_hjnt = x(7 + 1:7 + nHndl);

        v_oSphr = x(np + 1:np + 3, :);
        omega_sphr = x(np + 4:np + 6, :);
        omega_hjnt = x(np + 7:end, :);
        
        xdot_plnt = sen.plant.xdot(iStep, :)';
        a_plnt = xdot_plnt(np + 1:end, :);

        a_oSphr = xdot_plnt(np + 1: np + 3);
        alpha_sphr = xdot_plnt(np + 4:np + 6, :);
        alpha_hjnt = xdot_plnt(np + 7:end, :);

        R_sphr = rotation.quat2rotm(quat_sphr');

        pro.R_sphr(:, :, iStep) = R_sphr;
        pro.omega_sphr(iStep, :) = omega_sphr';
        pro.alpha_sphr(iStep, :) = alpha_sphr';

        r_cSphr_rel_oSphr = R_sphr*params.robot.sphr.r_c_rel_o;
        r_cSphr = r_oSphr + R_sphr*params.robot.sphr.r_c_rel_o;
        v_cSphr = v_oSphr + cross(omega_sphr, R_sphr*params.robot.sphr.r_c_rel_o);
        a_cSphr = a_oSphr ...
            + cross(alpha_sphr, r_cSphr_rel_oSphr) ...
            + cross(omega_sphr, cross(omega_sphr, r_cSphr_rel_oSphr));

        pro.r_cSphr(iStep, :) = r_cSphr';
        pro.v_cSphr(iStep, :) = v_cSphr';
        pro.a_cSphr(iStep, :) = a_cSphr';

        for iShndl = 1:nShndl
            hndl = params.robot.hndl(iShndl);

            R_base_rel_sphr = hndl.R_base_rel_prnt;
            R_base = R_sphr*R_base_rel_sphr;
            R_hndl_rel_base = rotation.Rx(theta_hjnt(iShndl));
            R_hndl_rel_sphr = R_base_rel_sphr*R_hndl_rel_base;
            R_hndl = R_sphr*R_hndl_rel_sphr;

            r_cHndl_rel_oHndl = R_hndl*hndl.r_c_rel_o;
            r_oHndl_rel_oSphr = R_sphr*hndl.r_o_rel_oPrnt_fPrnt;
            r_oHndl = r_oSphr + r_oHndl_rel_oSphr;
            r_cHndl_rel_oSphr = r_cHndl_rel_oHndl + r_oHndl_rel_oSphr;
            r_cHndl = r_oSphr + r_cHndl_rel_oSphr;

            omega_hndl_rel_base = [omega_hjnt(iShndl); 0; 0];
            omega_hndl = omega_sphr + R_base*omega_hndl_rel_base;
        
            v_oHndl_rel_oSphr = cross(omega_sphr, r_oHndl_rel_oSphr);
            v_oHndl = v_oSphr + v_oHndl_rel_oSphr;
            v_cHndl_rel_oHndl = cross(omega_hndl, r_cHndl_rel_oHndl);
            v_cHndl = v_oSphr ...
                + v_oHndl_rel_oSphr + v_cHndl_rel_oHndl;

 
            alpha_hndl_rel_base = [alpha_hjnt(iShndl); 0; 0];

            alpha_hndl = alpha_sphr ...
                + R_base*alpha_hndl_rel_base ...
                + cross(omega_sphr, R_base*omega_hndl_rel_base);
            
            a_oHndl = a_oSphr ...
                + cross(alpha_sphr, r_oHndl_rel_oSphr) ...
                + cross(omega_sphr, cross(omega_sphr, r_oHndl_rel_oSphr));
            a_cHndl = a_oHndl ...
                + cross(alpha_hndl, r_cHndl_rel_oHndl) ...
                + cross(omega_hndl, cross(omega_hndl, r_cHndl_rel_oHndl));
            
            pro.hndl(iShndl).org.kin.lin.pos(iStep, :) = r_oHndl;
            pro.hndl(iShndl).org.kin.lin.vel(iStep, :) = v_oHndl;
            pro.hndl(iShndl).org.kin.lin.acc(iStep, :) = a_oHndl;

            pro.hndl(iShndl).com.kin.lin.pos(iStep, :) = r_cHndl';
            pro.hndl(iShndl).com.kin.lin.vel(iStep, :) = v_cHndl';
            pro.hndl(iShndl).com.kin.lin.acc(iStep, :) = a_cHndl';
            pro.hndl(iShndl).com.kin.rot.R(:, :, iStep) = R_hndl;
            pro.hndl(iShndl).com.kin.rot.omega(iStep, :) = omega_hndl';
            pro.hndl(iShndl).com.kin.rot.alpha(iStep, :) = alpha_hndl';

            if nShndl == 0 && nDhndl == 1
                r_cEnd_rel_oSphr = r_cHndl - r_oSphr;
                v_cEnd_rel_oSphr = v_cHndl - v_oSphr;
                a_cEnd_rel_oSphr = a_cHndl - a_oSphr;

                pro.r_cEnd_rel_oSphr(iStep, :) = r_cEnd_rel_oSphr';
                pro.v_cEnd_rel_oSphr(iStep, :) = v_cEnd_rel_oSphr';
                pro.a_cEnd_rel_oSphr(iStep, :) = a_cEnd_rel_oSphr';
            end

        end
        for iDhndl = 1:nDhndl
            idx1 = nShndl + 2*iDhndl - 1;    
            idx2 = nShndl + 2*iDhndl;

            hndl1 = params.robot.hndl(idx1);
            hndl2 = params.robot.hndl(idx2);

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
            r_oHndl1 = r_oHndl1_rel_oSphr + r_oSphr;

            r_cHndl1_rel_oSphr = r_cHndl1_rel_oHndl1 + r_oHndl1_rel_oSphr;
            r_cHndl1 = r_cHndl1_rel_oSphr + r_oSphr;
            r_oHndl2 = r_oHndl2_rel_oHndl1 + r_oHndl1;
        
            r_cHndl2_rel_oHndl1 = r_oHndl2_rel_oHndl1 + r_cHndl2_rel_oHndl2;
            r_oHndl1_rel_oSphr_fSphr = hndl1.r_o_rel_oPrnt_fPrnt;
            r_oHndl1_rel_oSphr = R_sphr*r_oHndl1_rel_oSphr_fSphr;
            r_cHndl2_rel_oSphr = r_cHndl2_rel_oHndl1 + r_oHndl1_rel_oSphr;
            r_cHndl2 = r_cHndl2_rel_oSphr + r_oSphr;


            omega_hndl1_rel_base1 = [omega_hjnt(idx1); 0; 0];
            omega_hndl2_rel_base2 = [omega_hjnt(idx2); 0; 0];
            omega_hndl1 = omega_sphr + R_base1*omega_hndl1_rel_base1;
            omega_hndl2 = omega_sphr + R_base1*omega_hndl1_rel_base1 ...
                                     + R_base2*omega_hndl2_rel_base2;
            
            v_oHndl1_rel_oSphr = cross(omega_sphr, r_oHndl1_rel_oSphr);
            v_oHndl1 = v_oSphr + v_oHndl1_rel_oSphr;

            v_cHndl1_rel_oHndl1 = cross(omega_hndl1, r_cHndl1_rel_oHndl1);
            v_cHndl1 = v_oSphr ...
                + v_oHndl1_rel_oSphr + v_cHndl1_rel_oHndl1;

            v_oHndl2_rel_oHndl1 = cross(omega_hndl1, r_oHndl2_rel_oHndl1);
            v_oHndl2 = v_oHndl2_rel_oHndl1 + v_oHndl1;
            v_cHndl2_rel_oHndl2 = cross(omega_hndl2, r_cHndl2_rel_oHndl2);
            v_cHndl2 = v_oSphr + v_oHndl1_rel_oSphr  ...
                + v_oHndl2_rel_oHndl1 + v_cHndl2_rel_oHndl2;

            
            alpha_hndl1_rel_base1 = [alpha_hjnt(idx1); 0; 0];
            alpha_hndl2_rel_base2 = [alpha_hjnt(idx2); 0; 0];

            alpha_hndl1 = alpha_sphr ...
                + R_base1*alpha_hndl1_rel_base1 ...
                + cross(omega_sphr, R_base1*omega_hndl1_rel_base1);

            alpha_hndl2 = alpha_sphr ...
                + R_base1*alpha_hndl1_rel_base1  ...
                + R_base2*alpha_hndl2_rel_base2  ...
                + cross(omega_sphr, R_base1*omega_hndl1_rel_base1) ...
                + cross(omega_sphr, R_base2*omega_hndl2_rel_base2) ...
                + cross(R_base1*omega_hndl1_rel_base1, R_base2*omega_hndl2_rel_base2);


            a_oHndl1 = a_oSphr ...
                + cross(alpha_sphr, r_oHndl1_rel_oSphr) ...
                + cross(omega_sphr, cross(omega_sphr, r_oHndl1_rel_oSphr));
            a_cHndl1 = a_oHndl1 ...
                + cross(alpha_hndl1, r_cHndl1_rel_oHndl1) ...
                + cross(omega_hndl1, cross(omega_hndl1, r_cHndl1_rel_oHndl1));

            a_oHndl2 = a_oHndl1 ...
                + cross(alpha_hndl1, r_oHndl2_rel_oHndl1) ...
                + cross(omega_hndl1, cross(omega_hndl1, r_oHndl2_rel_oHndl1));
            a_cHndl2 = a_oHndl2 ...
                + cross(alpha_hndl2, r_cHndl2_rel_oHndl2) ...
                + cross(omega_hndl2, cross(omega_hndl2, r_cHndl2_rel_oHndl2));        

      
            pro.hndl(idx1).org.kin.lin.pos(iStep, :) = r_oHndl1;
            pro.hndl(idx1).org.kin.lin.vel(iStep, :) = v_oHndl1;
            pro.hndl(idx1).org.kin.lin.acc(iStep, :) = a_oHndl1;


            pro.hndl(idx1).com.kin.lin.pos(iStep, :) = r_cHndl1';
            pro.hndl(idx1).com.kin.lin.vel(iStep, :) = v_cHndl1';
            pro.hndl(idx1).com.kin.lin.acc(iStep, :) = a_cHndl1';
            pro.hndl(idx1).com.kin.rot.R(:, :, iStep) = R_hndl1;
            pro.hndl(idx1).com.kin.rot.omega(iStep, :) = omega_hndl1';
            pro.hndl(idx1).com.kin.rot.alpha(iStep, :) = alpha_hndl1';

            pro.hndl(idx2).org.kin.lin.pos(iStep, :) = r_oHndl2;
            pro.hndl(idx2).org.kin.lin.vel(iStep, :) = v_oHndl2;
            pro.hndl(idx2).org.kin.lin.acc(iStep, :) = a_oHndl2;

    
            pro.hndl(idx2).com.kin.lin.pos(iStep, :) = r_cHndl2';
            pro.hndl(idx2).com.kin.lin.vel(iStep, :) = v_cHndl2';
            pro.hndl(idx2).com.kin.lin.acc(iStep, :) = a_cHndl2';
            pro.hndl(idx2).com.kin.rot.R(:, :, iStep) = R_hndl2;
            pro.hndl(idx2).com.kin.rot.omega(iStep, :) = omega_hndl2';
            pro.hndl(idx2).com.kin.rot.alpha(iStep, :) = alpha_hndl2';

            if nShndl == 0 && nDhndl == 1
                r_cEnd_rel_oSphr = r_cHndl2 - r_oSphr;
                v_cEnd_rel_oSphr = v_cHndl2 - v_oSphr;
                a_cEnd_rel_oSphr = a_cHndl2 - a_oSphr;

                pro.r_cEnd_rel_oSphr(iStep, :) = r_cEnd_rel_oSphr';
                pro.v_cEnd_rel_oSphr(iStep, :) = v_cEnd_rel_oSphr';
                pro.a_cEnd_rel_oSphr(iStep, :) = a_cEnd_rel_oSphr';
            end
        end
    
        mass_tot =  params.robot.sphr.mass;
        r_cTot_massed = params.robot.sphr.mass*r_cSphr;
        v_cTotl_massed =  params.robot.sphr.mass*v_cSphr;
        a_cTotl_massed =  params.robot.sphr.mass*a_cSphr;

        for iHndl = 1:params.robot.nHndl
            mass_tot = mass_tot + params.robot.hndl(iHndl).mass;
            r_cTot_massed = r_cTot_massed + params.robot.hndl(iHndl).mass*pro.hndl(iHndl).com.kin.lin.pos(iStep, :)';            
            v_cTotl_massed = v_cTotl_massed + params.robot.hndl(iHndl).mass*pro.hndl(iHndl).com.kin.lin.vel(iStep, :)';
            a_cTotl_massed = a_cTotl_massed + params.robot.hndl(iHndl).mass*pro.hndl(iHndl).com.kin.lin.acc(iStep, :)';
        end
        r_cTot_rel_oSphr = r_cTot_massed/mass_tot - r_oSphr;
        v_cTot_rel_oSphr = v_cTotl_massed/mass_tot - v_oSphr;
        a_cTot_rel_oSphr = a_cTotl_massed/mass_tot - a_oSphr;

        pro.r_cTot_rel_oSphr(iStep, :) = r_cTot_rel_oSphr';
        pro.v_cTot_rel_oSphr(iStep, :) = v_cTot_rel_oSphr';
        pro.a_cTot_rel_oSphr(iStep, :) = a_cTot_rel_oSphr';
    

        r_cntc_rel_oSphr = [0; 0; -(params.robot.sphr.rad + r_oSphr(3))/2];
        r_cntc = r_oSphr + r_cntc_rel_oSphr;
        v_cntc = v_oSphr + cross(omega_sphr, r_cntc_rel_oSphr);
        if obj.config.env.baseSurfaceContact == "IdealRotation"
            cntc_sig = 0;
            d_pen = -r_cntc(3)*2;

            vt_cntc = v_cntc(1:2, :);
            vt_cntc_mag = norm(v_cntc(1:2, :));
            vn_cntc = v_cntc(3);

            F_cntc = sen.sphr.dof.lin.con.frc(iStep, :)';

            Ff_cntc_mag = norm(F_cntc(1:2));
            Fn_cntc_mag = abs(F_cntc(3));
            
            Ff_cntc = F_cntc(1:2);
            Fn_cntc = F_cntc(3);
            
            mu_eff = 0;
        else
            cntc_sig = sen.contactBlock.baseSurface.ContactSignal(iStep);
            d_pen = sen.contactBlock.baseSurface.PenetrationDepth(iStep, :)';
            vn_cntc = sen.contactBlock.baseSurface.NormalVelocity(iStep, :)';
            vt_cntc = sen.contactBlock.baseSurface.TangentialVelocity(iStep, :)';
            vt_cntc_mag = norm(vt_cntc);

            Ff_cntc_mag = sen.contactBlock.baseSurface.FrictionalForceMagnitude(iStep, :)';
            Fn_cntc_mag = sen.contactBlock.baseSurface.NormalForceMagnitude(iStep, :)';
            
            Ff_cntc = core.contact.proj_ff(Ff_cntc_mag, vt_cntc);
            Fn_cntc = Fn_cntc_mag;

            F_cntc = [
                Ff_cntc; 
                Fn_cntc
                ];
            if norm(Fn_cntc_mag) > eps
                mu_eff = Ff_cntc_mag/Fn_cntc_mag;
            else
                mu_eff = 0;
            end            
        end

        r_oSphr_des = sen.ctrl.p_plant_des(iStep, 1:3)';
        quat_sphr_des = sen.ctrl.p_plant_des(iStep, 4:7)';
        theta_hjnt_des = sen.ctrl.p_plant_des(iStep, 8:np)';

        v_oSphr_des = sen.ctrl.v_plant_des(iStep, 1:3)';
        omega_sphr_des_fSphr = sen.ctrl.v_plant_des(iStep, 4:6)';
        omega_sphr_des = R_sphr*omega_sphr_des_fSphr;
        omega_hjnt_des = sen.ctrl.v_plant_des(iStep, 6+1:nv);

        a_oSphr_des = sen.ctrl.a_plant_des(iStep, 1:3)';
        alpha_sphr_des_fSphr = sen.ctrl.a_plant_des(iStep, 4:6)';
        alpha_sphr_des = R_sphr*alpha_sphr_des_fSphr;
        alpha_hjnt_des = sen.ctrl.a_plant_des(iStep, 6+1:nv);        

        % ubar1dot = sen.ctrl.ubar1dot(iStep, :)';
        % 
        % 
        % a_trck_ref = sen.ctrl.a_trck_ref(iStep, :)';
        % ctrl_ns = params.ctrl.ns;
        % z2 = sen.ctrl.z2(iStep, :)';
        % q1 = params.ctrl.q1;
        % q2 = params.ctrl.q2;
        % lambda = params.ctrl.lambda;
        % gamma = params.ctrl.gamma;
        % sdot = zeros(ctrl_ns, 1);
        % s = sen.ctrl.s(iStep, :)';

         V = sen.ctrl.V(iStep, :)';
         Vdot = sen.ctrl.Vdot(iStep, :)';
         z1dot = sen.ctrl.z1dot(iStep, :)';
         z2dot = sen.ctrl.z2dot(iStep, :)';
         sdot = sen.ctrl.sdot(iStep, :)';


        % switch obj.config.ctrl.mode
        %     case "LinearInequality"
        %         a_trck = a_plnt(1:2, :);
        %         z1dot = z2;
        %         z2dot = a_trck - a_trck_ref(1:2, 1);
        %         sdot = lambda.*z2 + z2dot;
        %         V = 0.5*sum(s'*s);
        %         Vdot = sum(s'*sdot);
        %         if Vdot > 1e-4
        %             temp_val = 1;
        %         end
        %     case "MechComTracker"
        %     case "PendComTracker"
        %     case "SphrKinTracker"
        %         sdot = a_oSphr_des(1:2, 1) - ubar1dot ...
        %                      + lambda.*sign(z2) + gamma.*abs(z2).^(q1./q2).*sign(z2);   
        %     otherwise
        % end

        pro.cntc.r_cntc_rel_oSphr(iStep, :) = r_cntc_rel_oSphr';
        pro.cntc.r_cntc(iStep, :) = r_cntc';
        pro.cntc.v_cntc(iStep, :) = v_cntc';
        pro.cntc.cntc_sig(iStep, :) = cntc_sig';
        pro.cntc.d_pen(iStep, :) = d_pen';
        pro.cntc.vn_cntc(iStep, :) = vn_cntc';
        pro.cntc.vt_cntc(iStep, :) = vt_cntc';
        pro.cntc.vt_cntc_mag(iStep, :) = vt_cntc_mag';
        pro.cntc.Ff_cntc_mag(iStep, :) = Ff_cntc_mag';
        pro.cntc.Fn_cntc_mag(iStep, :) = Fn_cntc_mag';
        pro.cntc.Ff_cntc(iStep, :) = Ff_cntc';
        pro.cntc.Fn_cntc(iStep, :) = Fn_cntc';
        pro.cntc.F_cntc(iStep, :) = F_cntc';
        pro.cntc.mu_eff(iStep, :) = mu_eff;

        pro.r_oSphr_des(iStep, :) = r_oSphr_des';
        pro.quat_sphr_des(iStep, :) = quat_sphr_des';
        pro.theta_hjnt_des(iStep, :) = theta_hjnt_des';

        pro.v_oSphr_des(iStep, :) = v_oSphr_des';
        pro.omega_sphr_des_fSphr(iStep, :) = omega_sphr_des_fSphr';
        pro.omega_sphr_des(iStep, :) = omega_sphr_des';
        pro.omega_hjnt_des(iStep, :) = omega_hjnt_des';
        
        pro.a_oSphr_des(iStep, :) = a_oSphr_des';
        pro.alpha_sphr_des_fSphr(iStep, :) = alpha_sphr_des_fSphr';
        pro.alpha_sphr_des(iStep, :) = alpha_sphr_des';
        pro.alpha_hjnt_des(iStep, :) = alpha_hjnt_des';
       
        pro.z1dot(iStep, :) = z1dot';
        pro.z2dot(iStep, :) = z2dot';
        pro.V(iStep, :) = V';
        pro.Vdot(iStep, :) = Vdot';
        pro.sdot(iStep, :) = sdot';
    end
    
        lambda = params.ctrl.lambda;
        gamma = params.ctrl.gamma;

    ctrl_ns = params.ctrl.ns;
    sdes = zeros(1e3 + 1, ctrl_ns);
    sdot_des = zeros(1e3 + 1, ctrl_ns);
    z1_sliding = zeros(1e3 + 1, ctrl_ns);
    z2_sliding = zeros(1e3 + 1, ctrl_ns);

    z1_arr = sen.ctrl.z1;
    s_arr = sen.ctrl.s;
    for i_s = 1:ctrl_ns
        z1 = z1_arr(:, i_s);
        s = s_arr(:, i_s);
        if  max(z1) - min(z1) < 1e-3
            z1_span = linspace(-1e-3, 1e-3, 1e3 + 1);
        else
            z1_span = linspace(min(z1),  max(z1), 1e3 + 1);
        end
        if  max(s) - min(s) < 1e-3
            s_span = linspace(-1e-3, 1e-3, 1e3 + 1);
        else
            s_span = linspace(min(s),  max(s), 1e3 + 1);
        end

        z1_sliding(:, i_s) = z1_span;
        sdes(:, i_s) = s_span;
        switch obj.config.ctrl.mode
            case "LinearInequality"
                z2_sliding(:, i_s) = - lambda(i_s)*z1_span;
                sdot_des(:, i_s) = -gamma(i_s)*s_span - sign(s_span);
            case "MechComTracker"
            case "PendComTracker"
            case "SphrKinTracker"
            otherwise
        end

    end

    pro.sdes = sdes;
    pro.sdot_des = sdot_des;
    pro.z1_sliding = z1_sliding;
    pro.z2_sliding = z2_sliding;

    switch simulator
        case "ODE"
            obj.simdata_.ode.pro = pro;
        case "SIMSCAPE"
            obj.simdata_.simscape.pro = pro;
        otherwise
            error("Internal Error")
    end    
end
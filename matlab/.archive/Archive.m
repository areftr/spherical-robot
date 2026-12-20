    check_rot = sphr_Io*sphr_alpha_sphr ...
    + cross(sphr_omega_sphr, sphr_Io*sphr_omega_sphr) ...
    + sphr_mass*cross(sphr_r_com, R_sphr'*a_sphr) ...
    - sphr_T_res_on_sphr;

    check_lin = sphr_a_sphr ... 
              + sphr_ALPHA_sphr*sphr_r_com ...
              + sphr_OMEGA_sphr*sphr_OMEGA_sphr*sphr_r_com ...
              - sphr_F_res_on_sphr/sphr_mass;
     sphr_T_on_sphr_check = sen.sphr.int_on_sphr.totTor(iStep, :)';



         omega_lHndl_target = sen.glb.rot_lHndl.omega(iStep, :)';
    sphr_omega_lHndl_target = R_sphr'*omega_lHndl_target;

    alpha_lHndl_target = sen.glb.rot_lHndl.alpha(iStep, :)';
    sphr_alpha_lHndl_target = R_sphr'*alpha_lHndl_target;

        omega_rHndl_target = sen.glb.rot_rHndl.omega(iStep, :)';
    sphr_omega_rHndl_target = R_sphr'*omega_rHndl_target;

    alpha_rHndl_target = sen.glb.rot_rHndl.alpha(iStep, :)';
    sphr_alpha_rHndl_target = R_sphr'*alpha_rHndl_target;

    % norm(sphr_omega_lHndl - sphr_omega_lHndl_target)
    % norm(sphr_alpha_lHndl - sphr_alpha_lHndl_target)

    % norm(sphr_omega_rHndl - sphr_omega_rHndl_target)
    % norm(sphr_alpha_rHndl - sphr_alpha_rHndl_target)


    R_lHndl_rel_lPin = rotation.Rx(theta_lMotor);



    alpha_lMotor = sen.lPin.lMotor.acc(iStep);
    alpha_sphr_target = sen.glb.rot_sphr.alpha(iStep, :)';
    sphr_alpha_sphr_target = R_sphr'*alpha_sphr;
    a_sphr_target = sen.glb.dof_lin_sphr.acc(iStep, :)';
    sphr_a_sphr_target = R_sphr'*a_sphr_target;  
    
    sphr_alpha_lHndl_rel_sphr = sphr_R_lPin*[alpha_lMotor; 0; 0];
    sphr_alpha_lHndl_target = sphr_alpha_sphr + ...
                       sphr_alpha_lHndl_rel_sphr + ...
                 cross(sphr_omega_sphr, ...
                       sphr_omega_lHdl_rel_sphr);

    alpha_rMotor = sen.rPin.rMotor.acc(iStep);
    sphr_alpha_rHndl_rel_sphr = sphr_R_rPin*[alpha_rMotor; 0; 0];
    sphr_alpha_rHndl_target = sphr_alpha_sphr + ...
                       sphr_alpha_rHndl_rel_sphr + ...
                 cross(sphr_omega_sphr, ...
                       sphr_omega_rHdl_rel_sphr);
    lError = norm(sphr_alpha_lHndl_target - sphr_alpha_lHndl);
    rError = norm(sphr_alpha_rHndl_target - sphr_alpha_rHdl);
    if(lError > tol || rError > tol)
        keyboard
    end

    
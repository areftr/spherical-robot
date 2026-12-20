function robot = v2()    
    R_XYZ_fun = rotation.R_from_seq('xyz');
    robot = utils.StructHandle(["sphr", "nHndl", "nDhndl", "nShndl", "hndl", "vis", "assm"]);

    %% Sphere Parameters
    robot.sphr.rad = 0.3; % (m)
    robot.sphr.mass = 1.5; % (kg)
    
    robot.sphr.r_c_rel_o = [0.; 0.; 0.]; % (m)
    robot.sphr.I_c_prnc = [0.1, 0.2, 0.3]; % (Kg.m^2)
    robot.sphr.I_c_prdc = [0., 0., 0.]; % (Kg.m^2)
    robot.sphr.I_c = rotation.cal_I_mat(robot.sphr.I_c_prnc, ...
                                         robot.sphr.I_c_prdc);
    robot.sphr.I_o = robot.sphr.I_c ...
            + robot.sphr.mass*rotation.cal_I_shift(robot.sphr.r_c_rel_o);

    robot.sphr.c = 0;
    
    %% Handles

    nDhndl = 3;
    nShndl = 2;
    nHndl = 2*nDhndl + nShndl;
    dim_hndl_fHndl = [ 0.02;  0.05;  robot.sphr.rad /3 ];
    
    r_cHndl_rel_oHndl_fHndl = [0.1; 0.1; -0.15]; % (m)
    mass_hndl = 0.5; % (kg)
    I_hndl_cHndl_prnc_fHndl = [0.2, 0.3, 0.5]; % (Kg.m^2)
    I_hndl_cHhdl_prdc_fHndl = [0.02, 0.04, -0.04]; % (Kg.m^2)
    k_hndl = 0.5;
    c_hndl = 0.1;
    r_oHndlX_rel_oPrnt_fPrnt = [2*robot.sphr.rad /3; 0.05; 0.04];
    
    
    for iHndl = 1:nShndl
        iAngle = (iHndl - 1)*(2*pi)/nShndl;

        robot.hndl(iHndl).dim = dim_hndl_fHndl;  %(m)  
        robot.hndl(iHndl).r_c_rel_o = r_cHndl_rel_oHndl_fHndl; % (m)
        robot.hndl(iHndl).mass = mass_hndl; % (kg)
        robot.hndl(iHndl).I_c_prnc = I_hndl_cHndl_prnc_fHndl + 0.01; % (Kg.m^2)
        robot.hndl(iHndl).I_c_prdc = I_hndl_cHhdl_prdc_fHndl; % (Kg.m^2)
        robot.hndl(iHndl).I_c = rotation.cal_I_mat(robot.hndl(iHndl).I_c_prnc, ...
                                            robot.hndl(iHndl).I_c_prdc); % (Kg.m^2)
        robot.hndl(iHndl).I_o = robot.hndl(iHndl).I_c ...
            + robot.hndl(iHndl).mass*rotation.cal_I_shift(robot.hndl(iHndl).r_c_rel_o);
        robot.hndl(iHndl).k = k_hndl;
        robot.hndl(iHndl).c = c_hndl;

        robot.hndl(iHndl).r_o_rel_oPrnt_fPrnt = ...
            rotation.Rz(iAngle)*r_oHndlX_rel_oPrnt_fPrnt; % (m)

        robot.hndl(iHndl).R_base_rel_prnt = rotation.Rz(iAngle)*R_XYZ_fun( 30*(pi/180), 61*(pi/180), 39*(pi/180));
        robot.hndl(iHndl).child = 0; 
        robot.hndl(iHndl).parent = 0; 
    end

    for iDhndl = 1:nDhndl
        idx1 = nShndl + 2*iDhndl - 1;
        idx2 = nShndl + 2*iDhndl;

        robot.hndl(idx1).dim = dim_hndl_fHndl;  %(m)  
        robot.hndl(idx1).r_c_rel_o = r_cHndl_rel_oHndl_fHndl; % (m)
        robot.hndl(idx1).mass = mass_hndl; % (kg)
        robot.hndl(idx1).I_c_prnc = I_hndl_cHndl_prnc_fHndl + 0.01; % (Kg.m^2)
        robot.hndl(idx1).I_c_prdc = I_hndl_cHhdl_prdc_fHndl - 0.002; % (Kg.m^2)
        robot.hndl(idx1).I_c = rotation.cal_I_mat(robot.hndl(idx1).I_c_prnc, ...
                                            robot.hndl(idx1).I_c_prdc); % (Kg.m^2)
        robot.hndl(idx1).I_o = robot.hndl(idx1).I_c ...
            + robot.hndl(idx1).mass*rotation.cal_I_shift(robot.hndl(idx1).r_c_rel_o);
        robot.hndl(idx1).k = k_hndl;
        robot.hndl(idx1).c = c_hndl;
    
        robot.hndl(idx1).r_o_rel_oPrnt_fPrnt =  [0.1; -0.1; 0.2]; % (m)
    
        robot.hndl(idx1).R_base_rel_prnt = R_XYZ_fun( 50.*(pi/180), 90.*(pi/180), 43.*(pi/180));
        robot.hndl(idx1).parent = 0;
    
        robot.hndl(idx1).child = idx2;
    
    
        
        robot.hndl(idx2).dim = dim_hndl_fHndl;  %(m)  
        robot.hndl(idx2).r_c_rel_o = r_cHndl_rel_oHndl_fHndl; % (m)
        robot.hndl(idx2).mass = mass_hndl; % (kg)
        robot.hndl(idx2).I_c_prnc = I_hndl_cHndl_prnc_fHndl; % (Kg.m^2)
        robot.hndl(idx2).I_c_prdc = I_hndl_cHhdl_prdc_fHndl; % (Kg.m^2)
        robot.hndl(idx2).I_c = rotation.cal_I_mat(robot.hndl(idx2).I_c_prnc, ...
                                            robot.hndl(idx2).I_c_prdc); % (Kg.m^2)
        robot.hndl(idx2).I_o = robot.hndl(idx2).I_c ...
            + robot.hndl(idx2).mass*rotation.cal_I_shift(robot.hndl(idx2).r_c_rel_o);
        robot.hndl(idx2).k = k_hndl;
        robot.hndl(idx2).c = c_hndl;
    
        robot.hndl(idx2).r_o_rel_oPrnt_fPrnt =  [0.1; 0.2 + idx2*0.02; -robot.hndl(idx1).dim(3)]; % (m)
    
        robot.hndl(idx2).R_base_rel_prnt = R_XYZ_fun( 0.30*(pi/180), 0.22*(pi/180), 90*(pi/180));
        robot.hndl(idx2).parent = idx1;
    
        robot.hndl(idx2).child = 0; 
    end
    robot.nDhndl = nDhndl;
    robot.nShndl = nShndl;
    robot.nHndl = nHndl;

    
    % %% Assemble
    % params.assm = struc
    %% Graphical Parameters
    robot.vis.rot_full_w1 = 0.03;
    robot.vis.rot_full_w2 = 0.001;
    robot.vis.rot_full_t = 0.04;
    
    robot.vis.rot_full_x = robot.sphr.rad + ...
        [-robot.vis.rot_full_t; -robot.vis.rot_full_t; 0; 0];
    robot.vis.rotVis_full_z = [
        robot.vis.rot_full_w1;
        0;
        0;
        robot.vis.rot_full_w2/2];
    robot.vis.rot_full_crsc = [robot.vis.rot_full_x, robot.vis.rotVis_full_z];
    
    
    robot.vis.rot_prtl_angle = pi/4;
    robot.vis.rot_prtl_offset = robot.vis.rot_prtl_angle/2;
    
    robot.vis.rot_prtl_w1 = robot.vis.rot_full_w2;
    robot.vis.rot_prtl_w2 = 0.05;
    robot.vis.rot_prtl_t = 0.04;
    
    robot.vis.rot_prtl_x = robot.sphr.rad + ...
        [0; 0; robot.vis.rot_prtl_t; robot.vis.rot_prtl_t];
    robot.vis.rot_prtl_z = [...
        robot.vis.rot_full_w1;
        0;
        0;
        robot.vis.rot_full_w2];
    robot.vis.rot_prtl_crsc = [robot.vis.rot_prtl_x, robot.vis.rot_prtl_z];
end
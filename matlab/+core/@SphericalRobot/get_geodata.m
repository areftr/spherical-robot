function geodata_data = get_geodata(obj, simdata, iStep)
    sen = simdata.sen;
    params = obj.params;

        nHndl = params.robot.nHndl;
        nShndl = params.robot.nShndl;
        nDhndl = params.robot.nDhndl;

        x_plant = sen.plant.x(iStep, :)';
        r_oSphr = x_plant(1:3, :);
        quat_sphr = x_plant(4:7, :);
        R_sphr = rotation.quat2rotm(quat_sphr');
        theta_hjnt_fBase = x_plant(7 + 1:7 + nHndl);


    geodata_data = struct();

    geodata_data.r_oSphr = r_oSphr;
    geodata_data.quat_sphr = sen.plant.x(iStep, 4:7)';
    geodata_data.R_sphr = R_sphr;
    geodata_data.hndl = struct();
    
        for iShndl = 1:nShndl
            
            hndl = params.robot.hndl(iShndl);
            R_base_rel_sphr = hndl.R_base_rel_prnt;
            R_base = R_sphr*R_base_rel_sphr;
            r_o_rel_fSphr_fSphr = hndl.r_o_rel_oPrnt_fPrnt;
            r_o_rel_oSphr = R_sphr*r_o_rel_fSphr_fSphr;
            r_o = r_o_rel_oSphr + r_oSphr;
            
            geodata_data.hndl(iShndl).dim = hndl.dim;
            geodata_data.hndl(iShndl).r_o = r_o;
            geodata_data.hndl(iShndl).r_o_rel_oSphr = r_o_rel_oSphr;
            geodata_data.hndl(iShndl).R_base = R_base;
            geodata_data.hndl(iShndl).R_base_rel_sphr = R_base_rel_sphr;
        end

        for iDhndl = 1:nDhndl
            idx1 = nShndl + 2*iDhndl - 1;
            idx2 = nShndl + 2*iDhndl;
            hndl1 = params.robot.hndl(idx1);
            hndl2 = params.robot.hndl(idx2);

            theta_hjnt1 = theta_hjnt_fBase(idx1);
        
            R_base1_rel_sphr = hndl1.R_base_rel_prnt;
            R_base1 = R_sphr*R_base1_rel_sphr;
            R_hndl1_rel_base1 = rotation.Rx(theta_hjnt1);
            R_hndl1_rel_sphr = R_base1_rel_sphr*R_hndl1_rel_base1;
            R_hndl1 = R_sphr*R_hndl1_rel_sphr;
            R_base2_rel_hndl1 = hndl2.R_base_rel_prnt;
            R_base2 = R_hndl1*R_base2_rel_hndl1;
            R_base2_rel_base1 = R_hndl1_rel_base1*R_base2_rel_hndl1;
            R_base2_rel_sphr = R_base1_rel_sphr*R_base2_rel_base1;

            r_oHndl2_rel_oHndl1_fHndl1 = hndl2.r_o_rel_oPrnt_fPrnt;
            r_oHndl2_rel_oHndl1_fBase1 = R_hndl1_rel_base1*r_oHndl2_rel_oHndl1_fHndl1;
            r_oHndl2_rel_oHndl1_fSphr = R_base1_rel_sphr*r_oHndl2_rel_oHndl1_fBase1;

            r_oHndl1_rel_oSphr_fSphr = hndl1.r_o_rel_oPrnt_fPrnt;
            r_oHndl1_rel_oSphr = R_sphr*r_oHndl1_rel_oSphr_fSphr;

            r_oHndl2_rel_oHndl1 = R_sphr*r_oHndl2_rel_oHndl1_fSphr;
            r_oHndl2_rel_oSphr = r_oHndl1_rel_oSphr + r_oHndl2_rel_oHndl1;

            
            geodata_data.hndl(idx1).dim = hndl1.dim;
            geodata_data.hndl(idx1).r_o = r_oHndl1_rel_oSphr + r_oSphr;
            geodata_data.hndl(idx1).r_o_rel_oSphr = r_oHndl1_rel_oSphr;
            geodata_data.hndl(idx1).R_base = R_base1;
            geodata_data.hndl(idx1).R_base_rel_sphr = R_base1_rel_sphr;
            
            geodata_data.hndl(idx2).dim = hndl2.dim;
            geodata_data.hndl(idx2).r_o_rel_oSphr = r_oHndl2_rel_oSphr;
            geodata_data.hndl(idx2).r_o = r_oHndl2_rel_oSphr + r_oSphr;
            geodata_data.hndl(idx2).R_base = R_base2;
            geodata_data.hndl(idx2).R_base_rel_sphr = R_base2_rel_sphr;            

        end


    % geodata_data.theta_lmtr_fLpin = sen.plant.x(iStep, 8)';
    % geodata_data.theta_rmtr_fRpin = sen.plant.x(iStep, 9)';
    % 
    % 
    % 
    % % 
    % % geodata_data.R_lpin_rel_sphr = params.robot.assm.R_lPin_rel_sphr;
    % % geodata_data.R_rpin_rel_sphr = params.robot.assm.R_rPin_rel_sphr;
    % 
    % geodata_data.R_lpin = geodata_data.R_sphr*params.robot.assm.R_lPin_rel_sphr;
    % geodata_data.R_rpin = geodata_data.R_sphr*params.robot.assm.R_rPin_rel_sphr;
    % 
    % geodata_data.R_lhdl_rel_lpin = rotation.Rx(geodata_data.theta_lmtr_fLpin);
    % geodata_data.R_lhdl_rel_sphr = params.robot.assm.R_lPin_rel_sphr*geodata_data.R_lhdl_rel_lpin;
    % geodata_data.R_lhdl = geodata_data.R_lpin*geodata_data.R_lhdl_rel_lpin;
    % 
    % geodata_data.R_rhdl_rel_rpin = rotation.Rx(geodata_data.theta_rmtr_fRpin);
    % geodata_data.R_rhdl_rel_sphr = params.robot.assm.R_rPin_rel_sphr*geodata_data.R_rhdl_rel_rpin;
    % geodata_data.R_rhdl = geodata_data.R_rpin*geodata_data.R_rhdl_rel_rpin;


end
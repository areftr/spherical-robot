 function [Fn_cntc, Ff_cntc, r_cntc_rel_oSphr, ...
    cntc_sig, d_pen, vn_cntc, vt_cntc, ...
    mu_eff, Fn_cntc_mag, Ff_cntc_mag] = dyn_cntc(r_oSphr, v_oSphr, omega_sphr, params)



        r_cntc_rel_oSphr = [0; 0; -(params.robot.sphr.rad + r_oSphr(3))/2];
        r_cntc = r_oSphr + r_cntc_rel_oSphr;
        v_cntc = v_oSphr + cross(omega_sphr, r_cntc_rel_oSphr);
        cntc_sig = r_cntc(3) < 0;
        if cntc_sig
            d_pen = -r_cntc(3)*2;
            vn_cntc = v_cntc(3);
            vt_cntc = v_cntc(1:2, 1);

            cntcModel = params.env.baseSurface.contactModel;
            
            [Fn_cntc_mag, Ff_cntc_mag] = core.contact.smoothmodel.cal_force(d_pen, vn_cntc, vt_cntc, cntcModel.params);
    
            Fn_cntc = Fn_cntc_mag;
            mu_eff = core.contact.smoothmodel.cal_mu_eff(norm(vt_cntc), cntcModel.params);
            Ff_cntc = core.contact.proj_ff(Ff_cntc_mag, vt_cntc);

        else
            d_pen = 0;
            vn_cntc = 0;
            vt_cntc = [0; 0];
            Fn_cntc = 0;
            Fn_cntc_mag = 0;
            Ff_cntc_mag = 0;
            mu_eff = 0;
            Ff_cntc = zeros(2, 1);
        end
end
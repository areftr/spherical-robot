function [fn_mag, ff_mag, s, fn_prim] = cal_force(d_pen, v_pen, vt, params)
    arguments
        d_pen (1, :)
        v_pen (1, :)
        vt (2, :)
        params 
    end

    s = core.contact.smoothmodel.smoothing(d_pen, params.normal.w);
    fn_prim = params.normal.k*d_pen - params.normal.b*v_pen;
    if fn_prim < 0
        fn_prim = 0;
    end

    if d_pen > eps
        fn_mag = s.*fn_prim;
    else
        fn_mag = 0;
    end

    % tan_vel_norm = norm(vt);
    % if tan_vel_norm > eps
    %     ff_direc = -tan_vel/tan_vel_norm;
    % else
    %    ff_direc = [0; 0];
    % end
    vt_mag = vecnorm(vt, 2, 1);
    ff_mag = core.contact.smoothmodel.cal_mu_eff(vt_mag, params)*fn_mag;
end
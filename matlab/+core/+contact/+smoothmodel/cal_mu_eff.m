function mu_eff = cal_mu_eff(vt_mag, params)
    arguments
        vt_mag (1, :) 
        params 
    end
    mu_s = params.frictional.mu_static;
    mu_d = params.frictional.mu_dynamic;
    vt_crit = params.frictional.v_crit;
    


% r = vt_mag./vt_crit;
% 
% s = (r<1).*(3*r.^2 - 2*r.^3) + (r>=1);
% 
% mu_eff = (r<1).*(mu_s .* s) + (r>=1).*(mu_d + (mu_s - mu_d).*exp(-(r-1).^2));


v_brk = vt_crit;
v_coul = v_brk/10;

gamma = 1;
lambda = 2.34;

v_st = v_brk/((gamma/lambda)^(1/lambda));

scale = exp(-gamma/lambda)*(gamma/lambda)^(gamma/lambda);

%% mu_eff by stribeck+columb (doc)
% mu_eff = (1/scale)*(mu_s - mu_d).* exp(-(vt_mag/v_st).^lambda).*(vt_mag/v_st).^gamma + ...
%      + mu_d*tanh(vt_mag/v_coul);

%% Custom with smoothing for column
% mu_eff = (mu_s - mu_d)*(1/scale).* exp(-(vt_mag/v_st).^lambda).*(vt_mag/v_st).^gamma + ...
%      + mu_d*(core.contact.smoothmodel.smoothing(vt_mag, v_brk));

mu_eff = interp1(params.mu_eff_db.x, params.mu_eff_db.y, vt_mag, 'nearest', 'extrap');



%% General Parameters
g = get_sclr("g");

%% Sphere Parameters
rad_sphr = get_sclr("rad_sphr");
mass_sphr = get_sclr("mass_sphr");

sphr_r_cSphr_rel_oSphr = get_vctr("sphr_r_cSphr_rel_oSphr");
sphr_I_sphr_cSphr_prnc = get_prnc("sphr_I_sphr_cSphr_prnc");
sphr_I_sphr_cSphr_prdc = get_prdc("sphr_I_sphr_cSphr_prdc");
sphr_I_sphr_cSphr = rotation.cal_I_mat(sphr_I_sphr_cSphr_prnc, ...
                                       sphr_I_sphr_cSphr_prdc);
sphr_I_sphr_oSphr = rotation.shift_Ic(sphr_I_sphr_cSphr, mass_sphr, ...
                                      sphr_r_cSphr_rel_oSphr);

%% General Handle and Linkage Parameters
sphr_r_oLHdl_rel_oSphr = get_vctr("sphr_r_oLHdl_rel_oSphr");
sphr_r_oRHdl_rel_oSphr = get_vctr("sphr_r_oRHdl_rel_oSphr");

R_lPin_rel_sphr = get_mtrx("R_lPin_rel_sphr");
R_rPin_rel_sphr = get_mtrx("R_rPin_rel_sphr");

%% Left Handle Parameters
lHdl_r_cLHdl_rel_oLHdl = get_vctr("lHdl_r_cLHdl_rel_oLHdl");
mass_lHdl = get_sclr("mass_lHdl");
lHdl_I_lHdl_cLHdl_prnc = get_prnc("lHdl_I_lHdl_cLHdl_prnc");
lHdl_I_lHdl_cLHdl_prdc = get_prdc("lHdl_I_lHdl_cLHdl_prdc");
lHdl_I_lHdl_cLHdl = rotation.cal_I_mat(lHdl_I_lHdl_cLHdl_prnc, ...
                                       lHdl_I_lHdl_cLHdl_prdc); % (Kg.m^2)
lHdl_I_lHdl_oLHdl = rotation.shift_Ic(lHdl_I_lHdl_cLHdl, mass_lHdl, ...
                                      lHdl_r_cLHdl_rel_oLHdl);

%% Right Handle Parameters
rHdl_r_cRHdl_rel_oRHdl = get_vctr("rHdl_r_cRHdl_rel_oRHdl");
mass_rHdl = get_sclr("mass_rHdl");
rHdl_I_rHdl_cRHdl_prnc = get_prnc("rHdl_I_rHdl_cRHdl_prnc");
rHdl_I_rHdl_cRHdl_prdc = get_prdc("rHdl_I_rHdl_cRHdl_prdc");
rHdl_I_rHdl_cRHdl = rotation.cal_I_mat(rHdl_I_rHdl_cRHdl_prnc, ...
                                       rHdl_I_rHdl_cRHdl_prdc); % (Kg.m^2)
rHdl_I_rHdl_oRHdl = rotation.shift_Ic(rHdl_I_rHdl_cRHdl, mass_rHdl, ...
                                      rHdl_r_cRHdl_rel_oRHdl);

%% Mixed and Total Parameters
R_pin_mix = get_mtrx("R_pin_mix");
% mass_totl = get_sclr("mass_totl");
mass_totl = mass_sphr + mass_lHdl + mass_rHdl;


%% Functions
function output = get_sclr(str)
    output = sym(str, 'real');
end

function output = get_vctr(str)
    output = zeros(3, 1, 'sym');
    output(1, 1) = sym(str + "_x", 'real');
    output(2, 1) = sym(str + "_y", 'real');
    output(3, 1) = sym(str + "_z", 'real');
end

function output = get_mtrx(str)
    output = sym(str + "_", [3, 3], 'real');
end


function output = get_prnc(str)
    output = zeros(3, 1, 'sym');
    output(1, 1) = sym(str + "_xx", 'real');
    output(2, 1) = sym(str + "_yy", 'real');
    output(3, 1) = sym(str + "_zz", 'real');
end

function output = get_prdc(str)
    output = zeros(3, 1, 'sym');
    output(1, 1) = sym(str + "_yz", 'real');
    output(2, 1) = sym(str + "_zx", 'real');
    output(3, 1) = sym(str + "_xy", 'real');
end






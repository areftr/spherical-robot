clear, clc
%#ok<*UNRCH>

%% Requirements
R_XYZ_fun = rotation.R_from_seq('xyz');

%% Configs (Prerun)
model_name = 'SphrRobot_model';

sim_by_ode = true;
sim_by_simscape = true;

reconfModel = false;

robotParamsFcn = @core.paramserver.robot.v2;

activateCtrl = false;
% ctrlMode = "HndlKinTracker";
% ctrlMode = "SphrKinTracker";
% ctrlMode = "PendComTracker";
% ctrlMode = "MechComTracker";
ctrlMode = "LinearInequality";

% set_param(model_name,'SimMechanicsOpenEditorOnUpdate','off')
% set_param(model_name,'SimMechanicsOpenEditorOnUpdate','on')

showSimMechanics = true;

% envBaseGroundContact = 'IdealRotation';
envBaseGroundContact = 'SimscapeContactModel';
% envBaseGroundContact = 'CustomContactModel';

dirvergantSolBaseGroundContact = 'Undefined';
% solBaseGroundContact = 'IdealRotation';
% solBaseGroundContact = 'SimscapeContactModel';
% solBaseGroundContact = 'CustomContactModel';

% initCondNormByIdealRotation = true;
initCondNormByIdealRotation = false;

% initCondTangByIdealRotation = true;
initCondTangByIdealRotation = false;
initCondOnPath = true;

% initCondAutoSetType = "None";
initCondAutoSetType = "AllForCheck";

%% Configs (PostRun)
active_animate = true;
show_vis = true;
showvis_all = false;
visconfig = struct();

visconfig.show_path = true;
visconfig.show_actuator = false;
visconfig.show_ctrl = false;

visconfig.show_cntc = true;
visconfig.cntc.show_f = true;
visconfig.cntc.show_v_cntc = true;
visconfig.cntc.show_fn_details = true;
visconfig.cntc.show_ff_details = true;

visconfig.show_kin = true;
visconfig.kin.show_sphr_lin = true;
visconfig.kin.show_sphr_rot = false;
visconfig.kin.show_hndl = false;
visconfig.kin.show_mech_com_lin = false;
visconfig.kin.show_mech_com_rot = false;
visconfig.kin.show_pend_com_lin = false;
visconfig.kin.show_pend_com_rot = false;


if show_vis == false
    visconfig = utils.assign_bool_fields(false, visconfig);
else
    if showvis_all
        visconfig = utils.assign_bool_fields(true, visconfig);
    end
end


%% Create main object
spherical_robot = core.SphericalRobot(...
    'RobotParamsFcn', robotParamsFcn, ...
    'envBaseSurfaceContact', envBaseGroundContact, ...
    'divergantSolBaseSurfaceContact', dirvergantSolBaseGroundContact, ...
    'envObstacles', 'NoObstacle', ...
    'reconfModel',reconfModel,...
    'ctrlActivate', activateCtrl, ...
    'ctrlMode', ctrlMode);
obj = spherical_robot;

%% Model Data
config = spherical_robot.config;
params = spherical_robot.params;

%% Simulation Parameters
params.sim.Tf = 1;
params.sim.ts_Max = 1e-3;
params.sim.ts_rec = 1e-3;
params.sim.odeopt = odeset('MaxStep', params.sim.ts_Max);

%% Simulation Initial Conditions
d_pen = 1e-6;

params.sim.init.sjnt.lin.pos = [
    -0.04;
    -0.05;
    params.robot.sphr.rad;
];
params.sim.init.sjnt.rot.pos = R_XYZ_fun( 0.*(pi/180), 0.*(pi/180), 0.*(pi/180));


params.sim.init.sjnt.lin.vel = [ 
    0.5;
    -0.1;
     0.2;
     ]*0;


params.sim.init.sjnt.rot.vel = [
    -params.sim.init.sjnt.lin.vel(2)/params.robot.sphr.rad;
    params.sim.init.sjnt.lin.vel(1)/params.robot.sphr.rad;
    -0.
];


for iShndl = 1:params.robot.nShndl
    params.sim.init.hjnt(iShndl).pos = (45.)*(pi/180) + (10.)*iShndl*(pi/180);
    params.sim.init.hjnt(iShndl).vel = (1.)*(2*pi) + (0.1)*iShndl*(2*pi);
end

for iDhndl = 1:params.robot.nDhndl
    idx1 = params.robot.nShndl + 2*params.robot.nDhndl - 1;
    idx2 = params.robot.nShndl + 2*params.robot.nDhndl;

    params.sim.init.hjnt(idx1).pos = (0.)*(pi/180);
    params.sim.init.hjnt(idx1).vel = (0.)/(2*pi);

    params.sim.init.hjnt(idx2).pos = (0.)*(pi/180);
    params.sim.init.hjnt(idx2).vel = (0.)*(2*pi);
end


if initCondOnPath
    [p_tar_ref_init, v_tar_ref_init, ~] = gen_kin_tar_ref(0, params);
    params.sim.init.sjnt.lin.pos = p_tar_ref_init;
    params.sim.init.sjnt.lin.vel = v_tar_ref_init;
end

spherical_robot.configureInitCond(...
    "initAutoType",initCondAutoSetType, ...
    "initCondNormByIdealRotation",initCondNormByIdealRotation, ...
    "initCondTangByIdealRotation", initCondTangByIdealRotation)

%% SIMSCAPE Simulation
if sim_by_simscape
    modelParams = utils.dataObjToSimulinkParameter(params);
    modelConfig = utils.dataObjToSimulinkParameter(config);
    simdata_simscape = spherical_robot.sim_by_simscape();
    N_simscape = simdata_simscape.N;
    timespan_simscape = simdata_simscape.timespan;
    sen_simscape = simdata_simscape.sen;
    pro_simscape = simdata_simscape.pro;    
end

%% ODE Simulation
if sim_by_ode
    simdata_ode = spherical_robot.sim_by_ode();
    N_ode = simdata_ode.N;
    timespan_ode = simdata_ode.timespan;
    sen_ode = simdata_ode.sen;
    pro_ode = simdata_ode.pro;
end

%% Varification
valtarget_list =[
    "Cntc_SimscapeVsAnalytic"
    "Kin_SimscapeVsAnalytic"
    "CtrlKin_SimscapeVsAnalytic"
    "Dyn_SimscapeVsAnalytic"
    "Cntc_OdeVsAnalytic"
    "Kin_OdeVsAnalytic"
    "CtrlKin_OdeVsAnalytic"
    "Dyn_OdeVsAnalytic"
    "Simulators"
]; 
valdata = spherical_robot.evaluate(valtarget_list);

%% Single Step Check
% spherical_robot.evaluate_step(1);

%% Plot Results
close all
spherical_robot.plot_results(visconfig)

%% Animation
if spherical_robot.is_simulated_by_ode && active_animate
    spherical_robot.animate(simdata_ode, "speed", 0.3)
end

%% Save for initrefac (IdealRotation -> matlabdata1; CustomContactModel -> matlabdata2)
if strcmp(envBaseGroundContact, 'IdealRotation')
    save(fullfile('initrefac_gen', 'matlabdata1.mat'), 'obj', '-v7.3');
elseif strcmp(envBaseGroundContact, 'CustomContactModel')
    save(fullfile('initrefac_gen', 'matlabdata2.mat'), 'obj', '-v7.3');
end

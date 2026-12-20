classdef SphericalRobot < handle
    % Parameters and Configurations
    properties (SetAccess = immutable)
        params = utils.StructHandle(["robot", "env", "ctrl", "sim", "val", "sys"])
        config = utils.StructHandle(["robot", "env", "ctrl", "sim", "val", "sol", "model"])
    end
    properties (Constant)
        % ParamsStructFields = ["robot", "env", "ctrl", "sim", "val", "sys"]
        % ConfigStructFields = ["robot", "env", "ctrl", "sim", "val", "sol", "model"]
        
        FieldBlockName = 'Field';
        BaseGroundBlockName = 'Base Surface';
        ObstaclesBlockName = 'Obstacles';
        SrfcBlkWordConnName = 'World';
        SrfcBlkGeometryConnName = 'Sphere Geometry';

        HandlesBlockName = 'Handles';
        HandlesBlockSphreConn = 'Sphere Frame';
        HandlesBlockSenOut = 'sen_hndl';
        HandlesBlockCmdIn = 'u';

        ConstrainedTranslationType = uint8(3)
        SenGroupArr = ["sphr", "hndl", "sys", "plant", "ctrl", "contactBlock"]
        ModelStorageFileName = 'model_storage.mat'
 
    end
    properties (Hidden)
        opt
        bd_
        simulinkModelName
        plantBlockRelPath

        workspace
    end

    properties (SetAccess=private)
        valtarget_list = []
        RobotParamsFcn = @core.paramserver.robot.v3
        is_simscape_prepared = false;
        is_initcond_configured = false;
        is_simulated_by_simscape = false
        is_simulated_by_ode = false;
        is_any_validation_performed = false
    end

    properties (Access=private)
        simdata_ = []
        vldlog_ = []
    end
    properties (Dependent)
        simdata_ode
        simdata_simscape
        vldlog
    end

    properties
        mysturct = struct()
        vldtargetinfo_map
    end
    methods


        function output = simdata(obj, simulator)
            arguments
                obj 
                simulator (1, 1) string 
            end
            switch simulator.lower
                case "simscape"
                    output = obj.simdata_simscape;
                case "ode"
                    output = obj.simdata_ode;
                otherwise
                    error("Request simulator " + simulator + " does not exists!")
            end
        end

        function output = get.simdata_simscape(obj)
            if ~obj.is_simulated_by_simscape
                error("No SIMSCAPE simulation is done!")
            end
            output = obj.simdata_.simscape;
        end 

        function output = get.simdata_ode(obj)
            if ~obj.is_simulated_by_ode
                error("No ODE simulation is done!")
            end
            output = obj.simdata_.ode;
        end

        function output = get.vldlog(obj)          
            output = obj.vldlog_;
        end        
    end
    methods
        function obj = SphericalRobot(...
                opt, ...
                conf)
            arguments
                opt.simulinkModelName char = 'SphrRobot_model'
                opt.plantBlockRelPath char = 'Plant'
                opt.prepare_simscape (1, 1) logical = false
                opt.reconfModel (1, 1) logical = false
                opt.RobotParamsFcn = @core.paramserver.robot.v1
                conf.envBaseSurface  core.contact.enums.SurfaceType = "FlatLevel"
                conf.envBaseSurfaceContact core.contact.enums.SurfaceContactType = "IdealRotation"
                conf.divergantSolBaseSurfaceContact core.contact.enums.SurfaceContactType = "Undefined"                
                conf.envObstacles core.enums.EnvObstacleMode = "RandomGenerate"
                conf.ctrlActivate (1, 1) logical = true
                conf.ctrlMode core.enums.ControlMode = "MechComTracker"
            end
            obj.RobotParamsFcn = opt.RobotParamsFcn;
            obj.opt = opt;
            obj.workspace = pwd;
            obj.parseInputConf(conf)
            

            obj.loadRobotParams();
            obj.loadEnvParams();
            obj.loadCtrlParams();
            obj.loadSysParams();
            obj.loadSimParams();
            obj.loadValParams();
            if opt.prepare_simscape
                obj.configureModel();
            end
            obj.checkConfiguration();
        end
        
        
        function checkConfiguration(obj)
            if obj.config.ctrl.is_active && obj.config.ctrl.mode == "PendComTracker"
                cond1 = obj.params.robot.nShndl == 0 && obj.params.robot.nDhndl == 1;
                cond2 = norm(obj.params.robot.sphr.r_c_rel_o) < 1e-10;
                cond3 = norm(obj.params.robot.hndl(1).r_c_rel_o) < 1e-10;
                cond4 = norm(obj.params.robot.hndl(1).r_o_rel_oPrnt_fPrnt) < 1e-10;
                cond5 = norm(obj.params.robot.hndl(2).r_o_rel_oPrnt_fPrnt) < 1e-10;
                
                if ~(cond1 && cond2 && cond3 && cond4 && cond5)
                    error("paramaters are not valid for pendulum com tracker mode")
                end
            end
            if obj.config.ctrl.is_active && obj.config.ctrl.mode == core.enums.ControlMode.LinearInequality
                cond1 = obj.config.sol.baseSurfaceContact == core.contact.enums.SurfaceContactType.IdealRotation;
                cond2 = obj.params.robot.nHndl == 2;
                if ~(cond1 && cond2 )
                    error("paramaters are not valid for linear inequality mode")
                end
            end
        end
        function recompile_model(obj)
            set_param(obj.simulinkModelName,'SimulationCommand','update');
        end
        plot_results(obj, visconfig)

        loadRobotParams(obj)
        addHandles(obj)
        loadEnvParams(obj)
        loadSimParams(obj)
        loadCtrlParams(obj)
        loadSysParams(obj)
        loadValParams(obj)
        configureModel(obj)
        addCubicSurface(obj, ObsBlockPath, surface_list, type)
        checkInitialCond(obj, opt)
        SetAutoInitCond(obj, opt)
        valdata = evaluate(obj)
        evaluate_step(obj, target_list, iStep)
        
        [xdot] = dyn_sys(obj, t, x_sys, params, config, opt);


        function simdata_ode = sim_by_ode(obj, opt)
            arguments
                obj 
                opt.timespan = [];
            end
            if ~obj.is_initcond_configured
                error("Initial Condition is not configured")
            end

            if isempty(opt.timespan)
                if obj.is_simulated_by_simscape
                    opt.timespan = obj.simdata_.simscape.timespan;
                else
                    opt.timespan = 0:obj.params.sim.ts_rec:obj.params.sim.Tf;
                end                
            end
             if opt.timespan(end) ~= obj.params.sim.Tf
                 warning("ODE endtime is not equal to sim params")
             end
            % options = odeset('RelTol', 1e-5, 'AbsTol', 1e-7, ...
            %                   'MaxStep', 1e-2, 'InitialStep', 1e-6);
            options = odeset('MaxStep', 1e-2);         
            [timespan_ode, x_sys] = ode45(@(t, x) obj.dyn_sys(t, x, obj.params, obj.config), opt.timespan, [obj.params.sim.init.x; zeros(obj.params.sys.ctrl.n, 1)], options);
            obj.simdata_.ode.timespan = timespan_ode;
            obj.simdata_.ode.N = length(timespan_ode);
            obj.simdata_.ode.x = x_sys;
            obj.is_simulated_by_ode = true;
    
            for iStep = obj.simdata_.ode.N:-1:1
                obj.dyn_sys(timespan_ode(iStep), x_sys(iStep, :)', obj.params, obj.config, iStep=iStep);
            end
            obj.process_simdata("ODE");
            simdata_ode = obj.simdata_.ode;
        end
        
        geodata_data = get_geodata(obj, simdata, iStep);
        process_simdata(obj, simulator);

        function simscape = sim_by_simscape(obj)
            if ~obj.is_initcond_configured
                error("Initial Condition is not configured")
            end
            if ~obj.is_simscape_prepared
                obj.configureModel()
            end
            simout = sim(obj.simulinkModelName);
            obj.is_simulated_by_simscape = true;
            obj.simdata_.simscape = struct();
            obj.simdata_.simscape.timespan = simout.tout;
            obj.simdata_.simscape.N = length(simout.tout);
            obj.simdata_.simscape.sen = utils.parse_simout(simout, obj.SenGroupArr);
            obj.process_simdata("SIMSCAPE");
            simscape = obj.simdata_.simscape;

            % if obj.config.env.baseSurfaceContact == core.contact.enums.SurfaceContactType.SimscapeContactModel
            %     vt_cntc_mag = obj.simdata_.simscape.pro.cntc.vt_cntc_mag;
            %     mu_eff = obj.simdata_.simscape.pro.cntc.mu_eff;
            %     vt_cntc_mag = vt_cntc_mag(mu_eff > eps);
            %     mu_eff = mu_eff(mu_eff > eps);
            % 
            %     utils.add_to_db_file(fullfile('Data', 'mu_eff_db.mat'), vt_cntc_mag, mu_eff);
            % end
        end

        function configureInitCond(obj, opt)
            arguments
                obj
                opt.initCondNormByIdealRotation (1, 1) logical = False
                opt.initCondTangByIdealRotation (1, 1) logical = False
                opt.initAutoType string {mustBeMember(opt.initAutoType, ...
                    ["AllForCheck", "OnRefrencePath", "None"])} = "None"
            end
            if opt.initAutoType ~= "None"
                obj.SetAutoInitCond("type", opt.initAutoType);
            end
            obj.checkInitialCond( ...
                "normByIdealRotation", opt.initCondNormByIdealRotation, ...
                "tangByIdealRotation", opt.initCondTangByIdealRotation);
            init = obj.params.sim.init;
            init.x = [
                init.sjnt.lin.pos;
                rotm2quat(init.sjnt.rot.pos)';
                vertcat(init.hjnt.pos);
                init.sjnt.lin.vel;
                init.sjnt.rot.vel
                vertcat(init.hjnt.vel);
                ];            
            obj.is_initcond_configured = true;
        end
        function show_vldlog(obj, target_list)
            arguments
                obj 
                target_list = [] 
            end
            if ~obj.is_any_validation_performed
                warning("No validation has been performed yet!")
                return
            end
            

            if isempty(target_list)
                target_list = obj.vldlog.evaluated_targets;
            end

            
            fprintf("\n**************************************\n")
            fprintf("**********validation Results**********\n")
            fprintf("**************************************\n")
        
            for iVldTarget = 1:length(target_list)
                vldTarget = target_list(iVldTarget);
                fprintf(obj.vldtargetinfo_map(vldTarget) +  ":\n")
                targetLog = obj.vldlog.(vldTarget);
                subtarget_list = fieldnames(targetLog);
                for iSubtarget=1:length(subtarget_list)
                    subTarget = subtarget_list{iSubtarget};
                    log_arr = targetLog.(subTarget);
                    if ~isa(log_arr, "utils.ValidationLogger")
                        error("Internal Error")
                    end
                    for iLog = 1:length(log_arr)
                        log = log_arr(iLog);
                        if log.is_initiated
                            if log.is_valid
                                if norm(log.errn_arr) == 0
                                    fprintf("    " + log.name + " is valid (caution: exact zero).\n");
                                else
                                    fprintf("    " + log.name + " is valid.\n");
                                end
                            else
                                fprintf("    !!!!    " + log.name + " is INVALID with error norm=%g.\n", norm(log.errn_arr));
                            end
                        else
                            fprintf("[" + log.name + " is not evaluated.]\n")
                        end
                    end
                end
            
            end            
        end
        function parseInputConf(obj, conf)
            obj.config.ctrl.is_active = conf.ctrlActivate;
            if ~obj.config.ctrl.is_active
                obj.config.ctrl.mode = core.enums.ControlMode.Inactive;
            else
                obj.config.ctrl.mode = conf.ctrlMode;
            end

            % Environment base surface 
            obj.config.env.baseSurface = conf.envBaseSurface;

            % Environment base surface contact
            obj.config.env.baseSurfaceContact = conf.envBaseSurfaceContact;
            
            % Solution based on base surface contact
            if conf.divergantSolBaseSurfaceContact == "Undefined"
                obj.config.sol.baseSurfaceContact = obj.config.env.baseSurfaceContact;
            else
                obj.config.sol.baseSurfaceContact = conf.divergantSolBaseSurfaceContact;
            end            
            
            % Obstacles
            obj.config.env.obstacle = conf.envObstacles;            
        end
        function create_logger(obj, target, name, dim, timespan, varargin)
            if length(dim) == 2
                n = dim(1);
                i = dim(2);
                logger_name = name + num2str(i);
            elseif isscalar(dim)
                n = dim;
                i = 1;
                logger_name = name;
            else
                error("Invalid argument for dim")
            end
            
            obj.vldlog_.(target).(name)(i) = utils.ValidationLogger(...
                length(timespan), n, varargin{:}, ...
                name=logger_name, ...
                timespan=timespan,...
                target=target,...
                targetInfo=obj.vldtargetinfo_map(target));
        end
    end
end
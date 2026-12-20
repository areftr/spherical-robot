function vldlog = evaluate(obj, vldtarget_list)
    arguments
        obj
        vldtarget_list string = ["Cntc_SimscapeVsAnalytic"
                                 "Dyn_SimscapeVsAnalytic"
                                 "Simulators"
                                ]
    end

    obj.valtarget_list = [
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
    obj.vldtargetinfo_map = containers.Map(...
        obj.valtarget_list, ...
        ["Contact Model 'SIMSCAPE' vs 'Analytic'"
         "Kinematic Model 'SIMSCAPE' vs 'Analytic'"
         "Controller Kinematic Model 'SIMSCAPE' vs 'Analytic'"
         "Dynamic Model 'SIMSCAPE' vs 'Analytic'"
         "Contact Model 'ODE' vs 'Analytic'"
         "Kinematic Model 'ODE' vs 'Analytic'"
         "Controller Kinematic Model 'ODE' vs 'Analytic'"
         "Dynamic Model 'ODE' vs 'Analytic'"
         "Simulators (ODE vs SIMSCAPE)"]);

    for iTarget = 1:length(vldtarget_list)
        if ~ismember(vldtarget_list(iTarget), obj.valtarget_list)
            error(vldtarget_list(iTarget) + " not found in validation target list")
        end
    end
    if unique(vldtarget_list) ~= vldtarget_list
        error("validation target list must be unique")
    end
    N_val_simscape = [];
    N_val_ode = [];
    
    vldtarget_list_simscape = [];
    vldtarget_list_ode = [];
    
    params = obj.params;
    nv = params.sys.plant.nv;
    nHndl = params.robot.nHndl;
    
    
    simulator_arr = ["Simscape", "Ode"];
    is_simulated_arr = [
        obj.is_simulated_by_simscape
        obj.is_simulated_by_ode];

    %#ok<*AGROW>
    for iSimulator = 1:2
        simulator = simulator_arr(iSimulator);
        %% Kinematic
        vldtarget = "Kin_" + simulator + "VsAnalytic";
        if ismember(vldtarget, vldtarget_list)
            is_possible = is_simulated_arr(iSimulator) && iSimulator == 1;
            if is_possible
                switch  simulator
                    case "Simscape"
                        simdata = obj.simdata_simscape;
                    case "Ode"
                        simdata = obj.simdata_ode;
                    otherwise
                        error("Internal Error")
                end
        
                obj.create_logger(vldtarget, "r_cSphr", 3, simdata.timespan);
                obj.create_logger(vldtarget, "v_cSphr", 3, simdata.timespan);
                obj.create_logger(vldtarget, "a_cSphr", 3, simdata.timespan);
        
                for iHndl = 1:obj.params.robot.nHndl
                    obj.create_logger(vldtarget, "r_cHndl", [3, iHndl], simdata.timespan);
                    obj.create_logger(vldtarget, "v_cHndl", [3, iHndl], simdata.timespan);
                    obj.create_logger(vldtarget, "a_cHndl", [3, iHndl], simdata.timespan);
                    obj.create_logger(vldtarget, "omega_hndl", [3, iHndl], simdata.timespan);
                    obj.create_logger(vldtarget, "alpha_hndl", [3, iHndl], simdata.timespan);
                end
                
                obj.create_logger(vldtarget, "r_cTotl_rel_oSphr", 3, simdata.timespan);
                obj.create_logger(vldtarget, "v_cTotl_rel_oSphr", 3, simdata.timespan);
                obj.create_logger(vldtarget, "a_cTotl_rel_oSphr", 3, simdata.timespan);
                if obj.config.ctrl.mode == "PendComTracker"
                    obj.create_logger(vldtarget, "r_cEnd_rel_oSphr", 3, simdata.timespan);
                    obj.create_logger(vldtarget, "v_cEnd_rel_oSphr", 3, simdata.timespan);
                    obj.create_logger(vldtarget, "a_cEnd_rel_oSphr", 3, simdata.timespan);
                end
        
                switch  simulator
                    case "Simscape"
                        vldtarget_list_simscape = [vldtarget_list_simscape; vldtarget];
                        N_val_simscape = simdata.N;
                    case "Ode"
                        vldtarget_list_ode = [vldtarget_list_ode; vldtarget];
                        N_val_ode = simdata.N;
                    otherwise
                        error("Internal Error")
                end
            else
                vldtarget_list(vldtarget_list == vldtarget) = [];
            end
        end
        
        %% Controller Kinematic
        vldtarget = "CtrlKin_" + simulator + "VsAnalytic";
        if ismember(vldtarget, vldtarget_list)
            is_possible = is_simulated_arr(iSimulator) && obj.config.ctrl.is_active && ...
                obj.config.ctrl.mode == "PendComTracker" || obj.config.ctrl.mode == "MechComTracker";
            if is_possible
                switch  simulator
                    case "Simscape"
                        simdata = obj.simdata_simscape;
                    case "Ode"
                        simdata = obj.simdata_ode;
                    otherwise
                        error("Internal Error")
                end
                

                obj.create_logger(vldtarget, "r_cTotl_rel_oSphr", 3, simdata.timespan);
                obj.create_logger(vldtarget, "v_cTotl_rel_oSphr", 3, simdata.timespan);
                if obj.config.ctrl.mode == "MechComTracker"
                    obj.create_logger(vldtarget, "a_cTotl_rel_oSphr", 3, simdata.timespan);
                elseif obj.config.ctrl.mode == "PendComTracker"
                    obj.create_logger(vldtarget, "r_cEnd_rel_oSphr", 3, simdata.timespan);
                    obj.create_logger(vldtarget, "v_cEnd_rel_oSphr", 3, simdata.timespan);
                    obj.create_logger(vldtarget, "a_cEnd_rel_oSphr", 3, simdata.timespan);
                end

                switch  simulator
                    case "Simscape"
                        vldtarget_list_simscape = [vldtarget_list_simscape; vldtarget];
                        N_val_simscape = simdata.N;
                    case "Ode"
                        vldtarget_list_ode = [vldtarget_list_ode; vldtarget];
                        N_val_ode = simdata.N;
                    otherwise
                        error("Internal Error")
                end
            else
                vldtarget_list(vldtarget_list == vldtarget) = [];
            end
        end
        
        %% Dynamic
        vldtarget = "Dyn_" + simulator + "VsAnalytic";
        if ismember(vldtarget, vldtarget_list)
            is_possible = is_simulated_arr(iSimulator);
            if is_possible
                switch  simulator
                    case "Simscape"
                        simdata = obj.simdata_simscape;
                    case "Ode"
                        simdata = obj.simdata_ode;
                    otherwise
                        error("Internal Error")
                end
        
                if obj.config.env.baseSurfaceContact == "IdealRotation"
                    obj.create_logger(vldtarget, "dyn_eq_min", 3 + nHndl, simdata.timespan);
                    obj.create_logger(vldtarget, "F_cntc", 3, simdata.timespan, is_data_stored=false);
                end
                obj.create_logger(vldtarget, "dyn_eq_aug", nv + 3, simdata.timespan);
                obj.create_logger(vldtarget, "dyn_eq", nv, simdata.timespan);
                for iHndl = 1:obj.params.robot.nHndl
                    obj.create_logger(vldtarget, "dyn_eq_hndl", [6, iHndl], simdata.timespan);
                end
                obj.create_logger(vldtarget, "dyn_eq_sphr", 6, simdata.timespan);
                switch  simulator
                    case "Simscape"
                        vldtarget_list_simscape = [vldtarget_list_simscape; vldtarget];
                        N_val_simscape = simdata.N;
                    case "Ode"
                        vldtarget_list_ode = [vldtarget_list_ode; vldtarget];
                        N_val_ode = simdata.N;
                    otherwise
                        error("Internal Error")
                end
        
        
            else
                vldtarget_list(vldtarget_list == vldtarget) = [];
            end
        end
        
        %% Contact Model
        vldtarget = "Cntc_" + simulator + "VsAnalytic";
        if ismember(vldtarget, vldtarget_list)
            is_possible = is_simulated_arr(iSimulator) && obj.config.env.baseSurfaceContact ~= "IdealRotation";
            if is_possible
                switch  simulator
                    case "Simscape"
                        simdata = obj.simdata_simscape;
                    case "Ode"
                        simdata = obj.simdata_ode;
                    otherwise
                        error("Internal Error")
                end            
                obj.create_logger(vldtarget, "F_cntc", 3, simdata.timespan, is_data_stored=false);
                obj.create_logger(vldtarget, "cntc_sig", 1, simdata.timespan);
                obj.create_logger(vldtarget, "d_pen", 1, simdata.timespan);
                obj.create_logger(vldtarget, "vn_cntc", 1, simdata.timespan, is_data_stored=false);
                obj.create_logger(vldtarget, "vt_cntc", 2, simdata.timespan, is_data_stored=false);
                obj.create_logger(vldtarget, "Fn_cntc", 1, simdata.timespan, is_data_stored=false);
                obj.create_logger(vldtarget, "Ff_cntc", 2, simdata.timespan, is_data_stored=false);
                obj.create_logger(vldtarget, "mu_eff", 1, simdata.timespan, is_data_stored=false);
                switch  simulator
                    case "Simscape"
                        vldtarget_list_simscape = [vldtarget_list_simscape; vldtarget];
                        N_val_simscape = simdata.N;
                    case "Ode"
                        vldtarget_list_ode = [vldtarget_list_ode; vldtarget];
                        N_val_ode = simdata.N;
                    otherwise
                        error("Internal Error")
                end
            else
                vldtarget_list(vldtarget_list == vldtarget) = [];
            end
        end
    
    end
    
    
    %% Simulators: ODE vs SIMSCAPE
    vldtarget = "Simulators";
    if ismember(vldtarget, vldtarget_list)
        is_possible = false;
        if obj.is_simulated_by_ode && obj.is_simulated_by_simscape
            if obj.simdata("simscape").N == obj.simdata("ode").N
                is_possible = true;
            end
        end
    
        if is_possible
            obj.create_logger(vldtarget, "x_sys", params.sys.n, obj.simdata_simscape.timespan);
            obj.create_logger(vldtarget, "xdot_sys", params.sys.n, obj.simdata_simscape.timespan);
            obj.create_logger(vldtarget, "x_sys", params.sys.n, obj.simdata_simscape.timespan);
            obj.create_logger(vldtarget, "v_cntc", 3, obj.simdata_simscape.timespan);
            obj.create_logger(vldtarget, "Fn_cntc", 1, obj.simdata_simscape.timespan);
            obj.create_logger(vldtarget, "Ff_cntc", 2, obj.simdata_simscape.timespan);
            obj.create_logger(vldtarget, "F_cntc", 3, obj.simdata_simscape.timespan);
            obj.create_logger(vldtarget, "mu_eff", 1, obj.simdata_simscape.timespan);
            if obj.config.ctrl.is_active
                obj.create_logger(vldtarget, "s", params.ctrl.nt, obj.simdata_simscape.timespan);
                obj.create_logger(vldtarget, "sdot", params.ctrl.nt, obj.simdata_simscape.timespan);
                obj.create_logger(vldtarget, "z1", params.ctrl.nt, obj.simdata_simscape.timespan);
                obj.create_logger(vldtarget, "z2", params.ctrl.nt, obj.simdata_simscape.timespan);
                obj.create_logger(vldtarget, "u_act", params.sys.plant.nu, obj.simdata_simscape.timespan);
                if obj.config.ctrl.mode == "PendComTracker" || obj.config.ctrl.mode == "MechComTracker"
                    obj.create_logger(vldtarget, "r_cTotl_rel_oSphr", 3, obj.simdata_simscape.timespan);
                    obj.create_logger(vldtarget, "v_cTotl_rel_oSphr", 3, obj.simdata_simscape.timespan);
                    if obj.config.ctrl.mode == "MechComTracker"
                        obj.create_logger(vldtarget, "a_cTotl_rel_oSphr", 3, obj.simdata_simscape.timespan);
                    elseif obj.config.ctrl.mode == "PendComTracker"
                        obj.create_logger(vldtarget, "r_cEnd_rel_oSphr", 3, obj.simdata_simscape.timespan);
                        obj.create_logger(vldtarget, "v_cEnd_rel_oSphr", 3, obj.simdata_simscape.timespan);
                        obj.create_logger(vldtarget, "a_cEnd_rel_oSphr", 3, obj.simdata_simscape.timespan);
                    end
                end
            end
            vldtarget_list_simscape = [vldtarget_list_simscape; vldtarget];
            N_val_simscape  = obj.simdata("simscape").N;
    
            vldtarget_list_ode = [vldtarget_list_ode; vldtarget];
            N_val_ode  = obj.simdata("ode").N;
        else
            vldtarget_list(vldtarget_list == vldtarget) = [];
        end
    end
    
    %% Evaluation Process
    if isempty(vldtarget_list)
        warning("No Validation could be performed")
        vldlog = [];
        return
    end
    
    
    fprintf("**************************************\n")
    if ~isempty(N_val_ode) && ~isempty(N_val_simscape)
        if N_val_ode == N_val_simscape
            fprintf("validation In process for simulation (shared) steps ...\n\n")
            for iStep = 1:N_val_simscape
                obj.evaluate_step(vldtarget_list, iStep)
            end
        else
            fprintf("validation In process for SIMSCAPE steps ...\n\n")
            for iStep = 1:N_val_simscape
                obj.evaluate_step(vldtarget_list_simscape, iStep)
            end
            
            fprintf("validation In process for ODE steps ...\n\n")
            for iStep = 1:N_val_ode
                obj.evaluate_step(vldtarget_list_ode, iStep)
            end            
        end    
    elseif isempty(N_val_ode) && ~isempty(N_val_simscape)
            fprintf("validation In process for SIMSCAPE steps ...\n\n")
            for iStep = 1:N_val_simscape
                obj.evaluate_step(vldtarget_list_simscape, iStep)
            end
    elseif ~isempty(N_val_ode) && isempty(N_val_simscape)
        fprintf("validation In process for ODE steps ...\n\n")
        for iStep = 1:N_val_ode
            obj.evaluate_step(vldtarget_list_ode, iStep)
        end
    else
        error("Internal err")
    end
    
    % if obj.is_any_validation_performed
    %     obj.vldlog_.evaluated_targets = unique([obj.vldlog_.evaluated_targets, vldtarget_list]);
    % else
        obj.vldlog_.evaluated_targets = vldtarget_list;
    % end
    obj.is_any_validation_performed = true;
    obj.show_vldlog(vldtarget_list);
    vldlog = obj.vldlog_;

end



function plot_results(obj, visconfig, opt)
arguments
    obj 
    visconfig 
    opt.mainSource string {mustBeMember(opt.mainSource, ...
        ["ODE", "SIMSCAPE", "Avilable"])} = "Avilable"
    opt.showSupSource logical = true
end

params = obj.params;

%% Visualization
if ~obj.is_simulated_by_simscape && obj.is_simulated_by_ode
    visconfig.show_source = "ODE";
elseif obj.is_simulated_by_simscape && ~obj.is_simulated_by_ode
    visconfig.show_source = "SIMSCAPE";
end


if opt.mainSource == "Avilable"
    if obj.is_simulated_by_simscape
        opt.mainSource = "SIMSCAPE";
    elseif obj.is_simulated_by_ode
        opt.mainSource = "ODE";
    else
        error("No simulation is done")
    end
end

switch opt.mainSource
    case "SIMSCAPE"
        if ~obj.is_simulated_by_simscape
            error("No SIMSCAPE simulation is done to be used as main")
        end
        simdata = obj.simdata("simscape");
        srcname_main = "SIMSCAPE";
        if opt.showSupSource && obj.is_simulated_by_ode
            simdata_sup = obj.simdata("ode");
            srcname_sup = "ODE";
        else
            opt.showSupSource = false;
        end
    case "ODE"
        simdata = obj.simdata("ode");
        srcname_main = "ODE";
        if ~obj.is_simulated_by_ode
            error("No ODE simulation is done to be used as main")
        end        
        if opt.showSupSource && obj.is_simulated_by_simscape
            sen_sup = obj.simdata("simscape").sen;
            srcname_sup = "SIMSCAPE";
        else
            opt.showSupSource = false;            
        end        
    otherwise
        error("Internal Error")
end

timespan = simdata.timespan;
sen = simdata.sen;
pro = simdata.pro;
legarr = {srcname_main};
legarr_withdes = {srcname_main, "Des_{ctrl}"};
legarr_withref = {srcname_main, "Ref"};
legarr_withdesandref = {srcname_main, "Des_{ctrl}", "Ref"};
N = simdata.N;

if opt.showSupSource
    timespan_sup = simdata_sup.timespan;
    sen_sup = simdata_sup.sen;
    pro_sup = simdata_sup.pro;
    legarr = {srcname_main, srcname_sup};
    legarr_withdes = {srcname_main, srcname_sup, "Des_{ctrl}"};
    legarr_withref = {srcname_main, srcname_sup, "Ref"};
    legarr_withdesandref = {srcname_main, srcname_sup, "Des_{ctrl}", "Ref"};
end


if ~obj.config.ctrl.is_active
    visconfig.show_ctrl = false;
end


if visconfig.show_ctrl
    figure("Name", "Controller:z and zdot", "NumberTitle", "off")
    for i = 1:params.ctrl.ns
        subplot(4, params.ctrl.ns, i)
        title("z1_" + num2str(i))
        hold on, grid on, box on     
        plot(timespan, sen.ctrl.z1(:, i), 'LineWidth', 1.5)
        if opt.showSupSource
            plot(timespan, sen_sup.ctrl.z1(:, i), 'LineWidth', 1.5, 'LineStyle', '-.')
        end
        if i == 1
            ylabel("z1")
        end

        subplot(4, params.ctrl.ns, params.ctrl.ns + i)
        hold on, grid on, box on    
        title("z1dot_" + num2str(i))
        plot(timespan, pro.z1dot(:, i), 'LineWidth', 1.5)
        if opt.showSupSource
            plot(timespan, pro_sup.z1dot(:, i), 'LineWidth', 1.5, 'LineStyle', '-.')
        end
        if i == 1
            ylabel("z1dot")
        end

        subplot(4, params.ctrl.ns, 2*params.ctrl.ns + i)
        hold on, grid on, box on     
        title("z2_" + num2str(i))
        plot(timespan, sen.ctrl.z2(:, i), 'LineWidth', 1.5)
        if opt.showSupSource
            plot(timespan, sen_sup.ctrl.z2(:, i), 'LineWidth', 1.5, 'LineStyle', '-.')
        end
        if i == 1
            ylabel("z2")
        end

        subplot(4, params.ctrl.ns, 3*params.ctrl.ns + i)
        hold on, grid on, box on
        title("z2dot_" + num2str(i))
        plot(timespan, pro.z2dot(:, i), 'LineWidth', 1.5)
        if opt.showSupSource
            plot(timespan, pro_sup.z2dot(:, i), 'LineWidth', 1.5, 'LineStyle', '-.')
        end
        if i == 1
            ylabel("z2dot")
        end
        xlabel("Time (s)")        
    end



    figure("Name", "Controller:s and sdot", "NumberTitle", "off")
    for i = 1:params.ctrl.ns
        subplot(2, params.ctrl.ns, i)
        hold on, grid on, box on     
        plot(timespan, sen.ctrl.s(:, i), 'LineWidth', 1.5)
        if opt.showSupSource
            plot(timespan, sen_sup.ctrl.s(:, i), 'LineWidth', 1.5, 'LineStyle', '-.')
        end
        if i == 1
            ylabel("s")
        end

        subplot(2, params.ctrl.ns, params.ctrl.ns + i)
        hold on, grid on, box on     
        plot(timespan, pro.sdot(:, i), 'LineWidth', 1.5)
        if opt.showSupSource
            plot(timespan, pro_sup.sdot(:, i), 'LineWidth', 1.5, 'LineStyle', '-.')
        end
        if i == 1
            ylabel("sdot")
            legend(legarr)
        end
        xlabel("Time (s)")
    end
    
    



    figure("Name", "Controller:Lyapunov", "NumberTitle", "off")
    subplot(2, 1, 1)
    hold on, grid on, box on
    title("V")       
    plot(timespan, pro.V, 'LineWidth', 1.5)
    if opt.showSupSource
        plot(timespan, pro_sup.V, 'LineWidth', 1.5, 'LineStyle', '-.')
    end

    subplot(2, 1, 2)
    hold on, grid on, box on
    title("Vdot")       
    plot(timespan, pro.Vdot, 'LineWidth', 1.5)
    if opt.showSupSource
        plot(timespan, pro_sup.Vdot, 'LineWidth', 1.5, 'LineStyle', '-.')
    end        
    xlabel("Time (s)")
    legend(legarr)


    figure("Name", "Controller:z phase plane", "NumberTitle", "off")
    for i = 1:params.ctrl.nt
        subplot(1, params.ctrl.nt, i)
        hold on, grid on, box on
        title("state" + num2str(i))
        plot(sen.ctrl.z1(:, i), sen.ctrl.z2(:, i), 'LineWidth', 1.5)
        if opt.showSupSource
            plot(sen_sup.ctrl.z1(:, i), sen_sup.ctrl.z2(:, i), 'LineWidth', 1.5, 'LineStyle', '-.')
        end
        plot(pro.z1_sliding(:, i), pro.z2_sliding(:, i), 'LineWidth', 1.5, 'LineStyle', ':')
        xlabel("z_1")
        if i ==1
            ylabel("z_2")
            legend(legarr_withdes)
        end
    end

    figure("Name", "Controller:s phase plane", "NumberTitle", "off")
    for i = 1:params.ctrl.nt
        subplot(1, params.ctrl.nt, i)
        hold on, grid on, box on
        title("state" + num2str(i))
        plot(sen.ctrl.s(:, i), pro.sdot(:, i))
        if opt.showSupSource
            plot(sen_sup.ctrl.s(:, i), pro_sup.sdot(:, i), 'LineStyle', '-.')
        end
        plot(pro.sdes(:, i), pro.sdot_des(:, i), 'LineWidth', 1.5, 'LineStyle', ':')
        xlabel("s")
        if i == 1
            ylabel("sdot")
            legend(legarr_withdes)
        end
    end
end

if visconfig.show_path
    figure("Name", "Reference Trajectory", "NumberTitle", "off")
    hold on, grid on, box on
    title("Sphere origin")
    view(3)
    
    plot3(sen.sphr.dof.lin.kin.pos(:, 1), ...
          sen.sphr.dof.lin.kin.pos(:, 2), ...
          sen.sphr.dof.lin.kin.pos(:, 3))
    if opt.showSupSource
        plot3(sen_sup.sphr.dof.lin.kin.pos(:, 1), ...
              sen_sup.sphr.dof.lin.kin.pos(:, 2), ...
              sen_sup.sphr.dof.lin.kin.pos(:, 3), 'LineStyle', '-.')
    end
    % plot3(pro.r_oSphr_des(:, 1), ...
    %       pro.r_oSphr_des(:, 2), ...
    %       pro.r_oSphr_des(:, 3), "LineStyle", ':')
    
    plot3(sen.ctrl.p_trck_ref(:, 1), ...
          sen.ctrl.p_trck_ref(:, 2), ...
          sen.ctrl.p_trck_ref(:, 3), "LineStyle", "--")
    
    
    zlim([0, 2*params.robot.sphr.rad])
    xlim padded, ylim padded, zlim padded
    
    xlabel("X"), ylabel("Y"), zlabel("Z")
    dim_x_grnd = [min([sen.ctrl.p_trck_ref(:, 1), sen.sphr.dof.lin.kin.pos(:, 1)], [], 'all')
                  max([sen.ctrl.p_trck_ref(:, 1), sen.sphr.dof.lin.kin.pos(:, 1)], [], 'all')];

    dim_y_grnd = [min([sen.ctrl.p_trck_ref(:, 2), sen.sphr.dof.lin.kin.pos(:, 2)], [], 'all')
                  max([sen.ctrl.p_trck_ref(:, 2), sen.sphr.dof.lin.kin.pos(:, 2)], [], 'all')];
    utils.plot_ground(dim_x_grnd, dim_y_grnd)
    legend([legarr_withref(:); 'Ground'])
end

if visconfig.show_kin
if visconfig.kin.show_sphr_lin
    if opt.showSupSource
        timespan_arr = {
            timespan
            timespan_sup
            timespan
        };
        pos = {
            sen.sphr.dof.lin.kin.pos
            sen_sup.sphr.dof.lin.kin.pos
            % pro.r_oSphr_des
            sen.ctrl.p_trck_ref
            };
        vel = {
            sen.sphr.dof.lin.kin.vel
            sen_sup.sphr.dof.lin.kin.vel
            % pro.v_oSphr_des
            sen.ctrl.v_trck_ref
            };
        acc = {
            sen.sphr.dof.lin.kin.acc
            sen_sup.sphr.dof.lin.kin.acc
            % pro.a_oSphr_des
            sen.ctrl.a_trck_ref
            };
    else
        timespan_arr = {
            timespan
            timespan
        };        
        pos = {
            sen.sphr.dof.lin.kin.pos
            % pro.r_oSphr_des
            sen.ctrl.p_trck_ref
            };
        vel = {
            sen.sphr.dof.lin.kin.vel
            % pro.v_oSphr_des
            sen.ctrl.v_trck_ref
            };
        acc = {
            sen.sphr.dof.lin.kin.acc
            % pro.a_oSphr_des
            sen.ctrl.a_trck_ref
            };
    end
    utils.plot_dims(timespan_arr, pos, ...
        "figname", "Sphere Linear Position", ...
        "varname", "Sphere Linear Position (Global)",...
        "symbol", "r", ...
        "lables", legarr_withref, ...
        "unit", "m");    
    utils.plot_dims(timespan_arr, vel, ...
        "figname", "Sphere Linear Velocity", ...
        "varname", "Sphere Linear Velocity (Global)",...
        "symbol", "v", ...
        "lables", legarr_withref, ...
        "unit", "m/s");
    utils.plot_dims(timespan_arr, acc, ...
        "figname", "Sphere Linear Acceleration", ...
        "varname", "sphere Linear Acceleration (Global)",...
        "symbol", "a", ...
        "lables", legarr_withref, ...
        "unit", "m/s^2");
end
if visconfig.kin.show_sphr_rot
    if opt.showSupSource
        timespan_arr = {
            timespan
            timespan_sup
            timespan
        };        
        vel = {
            sen.sphr.dof.rot.kin.omega
            sen_sup.sphr.dof.rot.kin.omega
            % pro.omega_sphr_des_fSphr
            };
        acc = {
            sen.sphr.dof.rot.kin.alpha
            sen_sup.sphr.dof.rot.kin.alpha
            % pro.alpha_sphr_des_fSphr
            };
    else
        timespan_arr = {
            timespan
            timespan
        };         
        vel = {
            sen.sphr.dof.rot.kin.omega
            % pro.omega_sphr_des_fSphr
            };
        acc = {
            sen.sphr.dof.rot.kin.alpha
            % pro.alpha_sphr_des_fSphr
            };
    end    
    utils.plot_dims(timespan_arr, vel, ...
        "figname", "Sphere Angular Velocity (Local)", ...
        "varname", "Sphere Angular Velocity (Local)",...
        "symbol", "{\omega_s}", ...
        "unit", "rps",...
        "unitconv", 1/(2*pi));
    utils.plot_dims(timespan_arr, acc, ...
        "figname", "Sphere Angular Acceleration (Local)", ...
        "varname", "sphere Angular Acceleration (Local)",...
        "symbol", "{\alpha_s}", ...
        "unit", "rad/s^2", ...
        "lables", legarr);

    if opt.showSupSource
        timespan_arr = {
            timespan
            timespan_sup
            timespan
        };         
        vel = {
            pro.omega_sphr
            pro_sup.omega_sphr
            % pro.omega_sphr_des
            };
        acc = {
            pro.alpha_sphr
            pro_sup.alpha_sphr
            % pro.alpha_sphr_des
            };
        ignoremask = zeros(3, 3);
        ignoremask(3, 3) = true;
    else
        timespan_arr = {
            timespan
            timespan
        };         
        vel = {
            pro.omega_sphr
            % pro.omega_sphr_des
            };
        acc = {
            pro.alpha_sphr
            % pro.alpha_sphr_des
            };
        ignoremask = zeros(3, 2);
        ignoremask(3, 2) = true;      
    end

    utils.plot_dims(timespan_arr, vel, ...
        "figname", "Sphere Angular Velocity (Global)", ...
        "varname", "Sphere Angular Velocity (Global)",...
        "symbol", "{\omega_s}", ...
        "unit", "rps",...
        "unitconv", 1/(2*pi), ...
        "ignoremask", ignoremask);
    utils.plot_dims(timespan_arr, acc, ...
        "figname", "Sphere Angular Acceleration (Global)", ...
        "varname", "sphere Angular Acceleration (Global)",...
        "symbol", "{\alpha_s}", ...
        "lables", legarr, ...
        "unit", "rad/s^2", ...
        "lables", legarr_withdes, ...
        "legplots", [true; true; false]);

end

if visconfig.kin.show_hndl
    figure("Name", "Handles Kinematic Data", "NumberTitle", "off")
    nHndl = params.robot.nHndl;
    for iHndl = 1:nHndl
        subplot(3, nHndl, iHndl)
        hold on, box on, grid on
        title("Handle" + num2str(iHndl))
        plot(timespan, sen.hndl(iHndl).dof.kin.pos*180/pi, "LineWidth", 1.5)
        if opt.showSupSource
            plot(timespan_sup, sen_sup.hndl(iHndl).dof.kin.pos*180/pi, "LineWidth", 1.5, 'LineStyle', '-.')
        end
        % plot(timespan, pro.theta_hjnt_des(:, iHndl)*180/pi, "LineWidth", 1.5, 'LineStyle', ':')
        
        ylim padded
        if iHndl == 1
            ylabel('{\theta} (deg)')
        end
        if iHndl == nHndl
            legend(legarr)
        end
        
        subplot(3, nHndl, iHndl + nHndl)
        hold on, box on, grid on
        plot(timespan, sen.hndl(iHndl).dof.kin.vel/(2*pi), "LineWidth", 1.5)
        if opt.showSupSource
            plot(timespan_sup, sen_sup.hndl(iHndl).dof.kin.vel/(2*pi), "LineWidth", 1.5, 'LineStyle', '-.')
        end
        % plot(timespan, pro.omega_hjnt_des(:, iHndl)/(2*pi), "LineWidth", 1.5, 'LineStyle', ':')
        ylim padded
        if iHndl == 1
            ylabel('{\omega} (rps)')
        end
        
        
        subplot(3, nHndl, iHndl + 2*nHndl)
        hold on, box on, grid on
        plot(timespan, sen.hndl(iHndl).dof.kin.acc, "LineWidth", 1.5)
        if opt.showSupSource
            plot(timespan_sup, sen_sup.hndl(iHndl).dof.kin.acc, "LineWidth", 1.5, 'LineStyle', '-.')
        end
        % plot(timespan,  pro.alpha_hjnt_des(:, iHndl), "LineWidth", 1.5, 'LineStyle', ':')
        ylim padded
        xlabel("Time (s)"), 
        if iHndl == 1
            ylabel('{\alpha} (rad/s^2)')
        end
    end
end


if obj.config.ctrl.mode ~= "MechComTracker"
    visconfig.kin.show_mech_com_lin = false;
    visconfig.kin.show_mech_com_rot = false;
end
if visconfig.kin.show_mech_com_lin
    if opt.showSupSource
        timespan_arr = {
            timespan
            timespan_sup
            timespan
        };
        pos = {
            squeeze(sen.ctrl.linKin_cMech_rel_oSphr(:, 1, :))'
            squeeze(sen_sup.ctrl.linKin_cMech_rel_oSphr(:, 1, :))'
            squeeze(sen.ctrl.linKin_cMech_rel_oSphr_des(:, 1, :))'
            };
        vel = {
            squeeze( sen.ctrl.linKin_cMech_rel_oSphr(:, 2, :))'
            squeeze( sen_sup.ctrl.linKin_cMech_rel_oSphr(:, 2, :))'
            squeeze(sen.ctrl.linKin_cMech_rel_oSphr_des(:, 2, :))'
            };
        acc = {
            squeeze( sen.ctrl.linKin_cMech_rel_oSphr(:, 3, :))'
            squeeze(sen_sup.ctrl.linKin_cMech_rel_oSphr(:, 3, :))'
            squeeze( sen.ctrl.linKin_cMech_rel_oSphr_des(:, 3, :))'
            };
    else
        timespan_arr = {
            timespan
            timespan
        };
        pos = {
            squeeze(sen.ctrl.linKin_cMech_rel_oSphr(:, 1, :))'
            squeeze(sen.ctrl.linKin_cMech_rel_oSphr_des(:, 1, :))'
            };
        vel = {
            squeeze( sen.ctrl.linKin_cMech_rel_oSphr(:, 2, :))'
            squeeze(sen.ctrl.linKin_cMech_rel_oSphr_des(:, 2, :))'
            };
        acc = {
            squeeze( sen.ctrl.linKin_cMech_rel_oSphr(:, 3, :))'
            squeeze( sen.ctrl.linKin_cMech_rel_oSphr_des(:, 3, :))'
            };
    end
    utils.plot_dims(timespan_arr, pos, ...
        "figname", "Mechanism relative COM Pos", ...
        "varname", "Mechanism COM position relative to sphere origin (Global)",...
        "symbol", "r", ...
        "lables", legarr_withdes, ...
        "unit", "m");    
    utils.plot_dims(timespan_arr, vel, ...
        "figname", "Mechanism relative COM Vel", ...
        "varname", "Mechanism COM velocity relative to sphere origin (Global)",...
        "symbol", "v", ...
        "lables", legarr_withdes, ...
        "unit", "m/s");
    utils.plot_dims(timespan_arr, acc, ...
        "figname", "Mechanism relative COM Acc", ...
        "varname", "Mechanism COM Acceleration relative to sphere origin (Global)",...
        "symbol", "a", ...
        "lables", legarr_withdes, ...
        "unit", "m/s^2");
end

if visconfig.kin.show_mech_com_rot
    figure("Name", "Mechanism COM relative position in target frame", "NumberTitle", "off")

    subplot(3, 1, 1)
    hold on, grid on, box on
    title("Mechanism COM relative distance")
    plot(timespan, squeeze(sen.ctrl.rotKin_cMech_rel_oSphr(1, 1, :))', 'LineWidth', 2)
    if opt.showSupSource
        plot(timespan_sup, squeeze(sen_sup.ctrl.rotKin_cMech_rel_oSphr(1, 1, :))', 'LineWidth', 2, 'LineStyle', '-.')
    end
    plot(timespan, squeeze(sen.ctrl.rotKin_cMech_rel_oSphr_des(1, 1, :))', 'LineWidth', 2)
    ylabel("\rho (m)")
    ylim padded


    subplot(3, 1, 2)
    hold on, grid on, box on
    title("Mechanism COM relative altitude")
    plot(timespan, squeeze(sen.ctrl.rotKin_cMech_rel_oSphr(2, 1, :))'*180/pi, 'LineWidth', 2)
    if opt.showSupSource
        plot(timespan_sup, squeeze(sen_sup.ctrl.rotKin_cMech_rel_oSphr(2, 1, :))'*180/pi, 'LineWidth', 2, 'LineStyle', '-.')
    end
    plot(timespan, squeeze(sen.ctrl.rotKin_cMech_rel_oSphr_des(2, 1, :))'*180/pi, 'LineWidth', 2)
    ylabel("\phi (deg)")
    ylim padded
    
    subplot(3, 1, 3)
    hold on, grid on, box on
    title("Mechanism COM relative azimuth")
    plot(timespan, squeeze(sen.ctrl.rotKin_cMech_rel_oSphr(3, 1, :))'*180/pi, 'LineWidth', 2)
    if opt.showSupSource
        plot(timespan_sup, squeeze(sen_sup.ctrl.rotKin_cMech_rel_oSphr(3, 1, :))'*180/pi, 'LineWidth', 2, 'LineStyle', '-.')
    end
    plot(timespan, squeeze(sen.ctrl.rotKin_cMech_rel_oSphr_des(3, 1, :))'*180/pi, 'LineWidth', 2)
    ylabel("\psi (deg)")
    ylim padded
    xlabel("Time (s)")
    legend(legarr_withdes)


    figure("Name", "Mechanism COM relative velocity in target frame", "NumberTitle", "off")

    subplot(3, 1, 1)
    hold on, grid on, box on
    title("Mechanism COM relative distance derivative")
    plot(timespan, squeeze(sen.ctrl.rotKin_cMech_rel_oSphr(1, 2, :))', 'LineWidth', 2)
    if opt.showSupSource
        plot(timespan_sup, squeeze(sen_sup.ctrl.rotKin_cMech_rel_oSphr(1, 2, :))', 'LineWidth', 2, 'LineStyle', '-.')
    end
    plot(timespan, squeeze(sen.ctrl.rotKin_cMech_rel_oSphr_des(1, 2, :))', 'LineWidth', 2)
    ylabel("d\rho/dt (m/s)")
    ylim padded


    subplot(3, 1, 2)
    hold on, grid on, box on
    title("Mechanism COM relative altitude derivative")
    plot(timespan, squeeze(sen.ctrl.rotKin_cMech_rel_oSphr(2, 2, :))'/(2*pi), 'LineWidth', 2)
    if opt.showSupSource
        plot(timespan_sup, squeeze(sen_sup.ctrl.rotKin_cMech_rel_oSphr(2, 2, :))'/(2*pi), 'LineWidth', 2, 'LineStyle', '-.')
    end
    plot(timespan, squeeze(sen.ctrl.rotKin_cMech_rel_oSphr_des(2, 2, :))'/(2*pi), 'LineWidth', 2)
    ylabel("d\phi/dt (rps)")
    ylim padded
    
    subplot(3, 1, 3)
    hold on, grid on, box on
    title("Mechanism COM relative azimuth derivative")
    plot(timespan, squeeze(sen.ctrl.rotKin_cMech_rel_oSphr(3, 2, :))'/(2*pi), 'LineWidth', 2)
    if opt.showSupSource
        plot(timespan_sup, squeeze(sen_sup.ctrl.rotKin_cMech_rel_oSphr(3, 2, :))'/(2*pi), 'LineWidth', 2, 'LineStyle', '-.')
    end
    plot(timespan, squeeze(sen.ctrl.rotKin_cMech_rel_oSphr_des(3, 2, :))'/(2*pi), 'LineWidth', 2)
    ylabel("d\psi/dt (rps)")
    ylim padded
    xlabel("Time (s)")
    legend(legarr_withdes)



    figure("Name", "Mechanism COM relative acceleration in target frame", "NumberTitle", "off")
    subplot(3, 1, 1)
    hold on, grid on, box on
    title("Mechanism COM relative distance second derivative")
    plot(timespan, squeeze(sen.ctrl.rotKin_cMech_rel_oSphr(1, 3, :))', 'LineWidth', 2)
    if opt.showSupSource
        plot(timespan_sup, squeeze(sen_sup.ctrl.rotKin_cMech_rel_oSphr(1, 3, :))', 'LineWidth', 2, 'LineStyle', '-.')
    end
    plot(timespan, squeeze(sen.ctrl.rotKin_cMech_rel_oSphr_des(1, 3, :))', 'LineWidth', 2)
    ylabel("d^2\rho/dt^2 (m/s^2)")
    ylim padded


    subplot(3, 1, 2)
    hold on, grid on, box on
    title("Mechanism COM relative altitude second derivative")
    plot(timespan, squeeze(sen.ctrl.rotKin_cMech_rel_oSphr(2, 3, :))', 'LineWidth', 2)
    if opt.showSupSource
        plot(timespan_sup, squeeze(sen_sup.ctrl.rotKin_cMech_rel_oSphr(2, 3, :))', 'LineWidth', 2, 'LineStyle', '-.')
    end
    plot(timespan, squeeze(sen.ctrl.rotKin_cMech_rel_oSphr_des(2, 3, :))', 'LineWidth', 2)
    ylabel("d^2\phi/dt^2 (rad/s^2)")
    ylim padded
    
    subplot(3, 1, 3)
    hold on, grid on, box on
    title("Mechanism COM relative azimuth second derivative")
    plot(timespan, squeeze(sen.ctrl.rotKin_cMech_rel_oSphr(3, 3, :))', 'LineWidth', 2)
    if opt.showSupSource
        plot(timespan_sup, squeeze(sen_sup.ctrl.rotKin_cMech_rel_oSphr(3, 3, :))', 'LineWidth', 2, 'LineStyle', '-.')
    end
    plot(timespan, squeeze(sen.ctrl.rotKin_cMech_rel_oSphr_des(3, 3, :))', 'LineWidth', 2)
    ylabel("d^2\psi/dt^2 (rad/s^2)")
    ylim padded
    xlabel("Time (s)")
    legend(legarr_withdes)
end


if obj.config.ctrl.mode ~= "PendComTracker"
    visconfig.kin.show_pend_com_lin = false;
    visconfig.kin.show_pend_com_rot = false;
end
if visconfig.kin.show_pend_com_lin
    if opt.showSupSource
        timespan_arr = {
            timespan
            timespan_sup
            timespan
        };
        pos = {
            squeeze(sen.ctrl.linKin_cPend_rel_oSphr(:, 1, :))'
            squeeze(sen_sup.ctrl.linKin_cPend_rel_oSphr(:, 1, :))'
            squeeze(sen.ctrl.linKin_cPend_rel_oSphr_des(:, 1, :))'
            };
        vel = {
            squeeze( sen.ctrl.linKin_cPend_rel_oSphr(:, 2, :))'
            squeeze( sen_sup.ctrl.linKin_cPend_rel_oSphr(:, 2, :))'
            squeeze(sen.ctrl.linKin_cPend_rel_oSphr_des(:, 2, :))'
            };
        acc = {
            squeeze( sen.ctrl.linKin_cPend_rel_oSphr(:, 3, :))'
            squeeze(sen_sup.ctrl.linKin_cPend_rel_oSphr(:, 3, :))'
            squeeze( sen.ctrl.linKin_cPend_rel_oSphr_des(:, 3, :))'
            };
    else
        timespan_arr = {
            timespan
            timespan
        };
        pos = {
            squeeze(sen.ctrl.linKin_cPend_rel_oSphr(:, 1, :))'
            squeeze(sen.ctrl.linKin_cPend_rel_oSphr_des(:, 1, :))'
            };
        vel = {
            squeeze( sen.ctrl.linKin_cPend_rel_oSphr(:, 2, :))'
            squeeze(sen.ctrl.linKin_cPend_rel_oSphr_des(:, 2, :))'
            };
        acc = {
            squeeze( sen.ctrl.linKin_cPend_rel_oSphr(:, 3, :))'
            squeeze( sen.ctrl.linKin_cPend_rel_oSphr_des(:, 3, :))'
            };
    end
    utils.plot_dims(timespan_arr, pos, ...
        "figname", "Pendulum COM relative position", ...
        "varname", "Pendulum COM relative position (Global)",...
        "symbol", "r", ...
        "lables", legarr_withdes, ...
        "unit", "m");    
    utils.plot_dims(timespan_arr, vel, ...
        "figname", "Pendulum COM relative velocity", ...
        "varname", "Pendulum COM relative velocity (Global)",...
        "symbol", "v", ...
        "lables", legarr_withdes, ...
        "unit", "m/s");
    utils.plot_dims(timespan_arr, acc, ...
        "figname", "Pendulum COM relative acceleration", ...
        "varname", "Pendulum COM relative acceleration (Global)",...
        "symbol", "a", ...
        "lables", legarr_withdes, ...
        "unit", "m/s^2");
end

if visconfig.kin.show_pend_com_rot
    figure("Name", "Pendulum COM relative position in helper frame", "NumberTitle", "off")
    subplot(2, 1, 1)
    hold on, grid on, box on
    title("Pendulum COM relative oreintation")
    plot(timespan, squeeze(sen.ctrl.rotKin_cPend_rel_oSphr(1, 1, :))'*180/pi, 'LineWidth', 2)
    if opt.showSupSource
        plot(timespan_sup, squeeze(sen_sup.ctrl.rotKin_cPend_rel_oSphr(1, 1, :))'*180/pi, 'LineWidth', 2, 'LineStyle', '-.')
    end
    plot(timespan, squeeze(sen.ctrl.rotKin_cPend_rel_oSphr_des(1, 1, :))'*180/pi, 'LineWidth', 2)
    ylabel("\phi (deg)")
    ylim padded
    
    subplot(2, 1, 2)
    hold on, grid on, box on
    plot(timespan, squeeze(sen.ctrl.rotKin_cPend_rel_oSphr(2, 1, :))'*180/pi, 'LineWidth', 2)
    if opt.showSupSource
        plot(timespan_sup, squeeze(sen_sup.ctrl.rotKin_cPend_rel_oSphr(2, 1, :))'*180/pi, 'LineWidth', 2, 'LineStyle', '-.')
    end
    plot(timespan, squeeze(sen.ctrl.rotKin_cPend_rel_oSphr_des(2, 1, :))'*180/pi, 'LineWidth', 2)
    ylabel("\psi (deg)")
    ylim padded
    xlabel("Time (s)")
    legend(legarr_withdes)


    figure("Name", "Pendulum COM relative velocity in helper frame", "NumberTitle", "off")
    subplot(2, 1, 1)
    hold on, grid on, box on
    title("Pendulum COM relative angular velocity")
    plot(timespan, squeeze(sen.ctrl.rotKin_cPend_rel_oSphr(1, 2, :))'/(2*pi), 'LineWidth', 2)
    if opt.showSupSource
        plot(timespan_sup, squeeze(sen_sup.ctrl.rotKin_cPend_rel_oSphr(1, 2, :))'/(2*pi), 'LineWidth', 2, 'LineStyle', '-.')
    end
    plot(timespan, squeeze(sen.ctrl.rotKin_cPend_rel_oSphr_des(1, 2, :))'/(2*pi), 'LineWidth', 2)
    ylabel("d\phi/dt (rps)")
    ylim padded
    
    subplot(2, 1, 2)
    hold on, grid on, box on
    plot(timespan, squeeze(sen.ctrl.rotKin_cPend_rel_oSphr(2, 2, :))'/(2*pi), 'LineWidth', 2)
    if opt.showSupSource
        plot(timespan_sup, squeeze(sen_sup.ctrl.rotKin_cPend_rel_oSphr(2, 2, :))'/(2*pi), 'LineWidth', 2, 'LineStyle', '-.')
    end
    plot(timespan, squeeze(sen.ctrl.rotKin_cPend_rel_oSphr_des(2, 2, :))'/(2*pi), 'LineWidth', 2)
    ylabel("d\psi/dt (rps)")
    ylim padded
    xlabel("Time (s)")
    legend(legarr_withdes)


    figure("Name", "Mechanism COM relative acceleration in helper frame", "NumberTitle", "off")
    subplot(2, 1, 1)
    hold on, grid on, box on
    title("Pendulum COM relative angular acceleration")
    plot(timespan, squeeze(sen.ctrl.rotKin_cPend_rel_oSphr(1, 3, :))', 'LineWidth', 2)
    if opt.showSupSource
        plot(timespan_sup, squeeze(sen_sup.ctrl.rotKin_cPend_rel_oSphr(1, 3, :))', 'LineWidth', 2, 'LineStyle', '-.')
    end
    plot(timespan, squeeze(sen.ctrl.rotKin_cPend_rel_oSphr_des(1, 3, :))', 'LineWidth', 2)
    ylabel("d^2\phi/dt^2 (rad/s^2)")
    ylim padded
    
    subplot(2, 1, 2)
    hold on, grid on, box on
    plot(timespan, squeeze(sen.ctrl.rotKin_cPend_rel_oSphr(2, 3, :))', 'LineWidth', 2)
    if opt.showSupSource
        plot(timespan_sup, squeeze(sen_sup.ctrl.rotKin_cPend_rel_oSphr(2, 3, :))', 'LineWidth', 2, 'LineStyle', '-.')
    end
    plot(timespan, squeeze(sen.ctrl.rotKin_cPend_rel_oSphr_des(2, 3, :))', 'LineWidth', 2)
    ylabel("d^2\psi/dt^2 (rad/s^2)")
    ylim padded
    xlabel("Time (s)")
    legend(legarr_withdes)
end
end

if visconfig.show_actuator
    nHndl = params.robot.nHndl;
    figure("Name", "Actuator Torque", "NumberTitle", "off")
    for iHndl = 1:nHndl
        subplot(nHndl, 1, iHndl)
        hold on, grid on, box on
        title("Handle" + num2str(iHndl))
        plot(timespan, sen.hndl(iHndl).dof.act, 'LineWidth', 2)
        if opt.showSupSource
            plot(timespan_sup, sen_sup.hndl(iHndl).dof.act, 'LineWidth', 2, 'LineStyle', '-.')
        end
        ylim padded
        xlabel("Time (s)")
        if iHndl == 1
            ylabel("Torque (N.m)")
        end
        if iHndl == nHndl
            legend(legarr)
        end
    end
end


if visconfig.cntc.show_f
    if opt.showSupSource
        frc = {
            pro.cntc.F_cntc
            pro_sup.cntc.F_cntc};
        timespan_arr = {
            timespan
            timespan_sup
        };        
    else
        frc = {
            pro.cntc.F_cntc};
        timespan_arr = {
            timespan
        };        
    end

    utils.plot_dims(timespan_arr, frc, ...
        "figname", "Contact Force", ...
        "varname", "Contact Force",...
        "symbol", "F_{cntc}", ...
        "unit", "N",...
        "lables", legarr);
end


if visconfig.cntc.show_v_cntc
    if opt.showSupSource
        v_cntc = {
            pro.cntc.v_cntc
            pro_sup.cntc.v_cntc};
        timespan_arr = {
            timespan
            timespan_sup
        };        
    else
        v_cntc = {
            pro.cntc.v_cntc};
        timespan_arr = {
            timespan
        };        
    end

    utils.plot_dims(timespan_arr, v_cntc, ...
        "figname", "Contact Velocity", ...
        "varname", "Contact Velocity",...
        "symbol", "v_{cntc}", ...
        "unit", "m/s",...
        "lables", legarr);
end


cntcModel = obj.params.env.baseSurface.contactModel;

if obj.config.env.baseSurfaceContact == "IdealRotation"
   visconfig.cntc.show_ff_details = false;
   visconfig.cntc.show_fn_details = false;
end

if visconfig.cntc.show_ff_details
    figure("Name", "Contact Friction Data:1", "NumberTitle", "off")
    subplot(2, 1, 1)
    hold on, grid on, box on
    title("Tangential Velocity Magnitude")
    
    plot(timespan, pro.cntc.vt_cntc_mag, 'LineWidth', 1.5)
    if opt.showSupSource
        plot(timespan_sup, pro_sup.cntc.vt_cntc_mag, 'LineWidth', 1.5, 'LineStyle', '-.')
    end
    plot(timespan, ones(N, 1)*cntcModel.params.frictional.v_crit, ...
             'LineStyle', ':', 'LineWidth', 2)
    legend([legarr(:); "v_{crit}"])
    ylim padded
    ylabel("|v_t| (m/s)")
    
    
    subplot(2, 1, 2)
    hold on, grid on, box on
    title("Effective Coeffient")
    plot(timespan, pro.cntc.mu_eff)
    if opt.showSupSource
        plot(timespan_sup, pro_sup.cntc.mu_eff, 'LineStyle', ':', 'LineWidth', 2)
    end
    legend(legarr)
    ylim padded
    ylabel("\mu_{eff}")
    
    
    figure("Name", "Contact Friction Data:2", "NumberTitle", "off")
    
    vt_mag_nSamples = 1e3 + 2;
    vt_mag_span_min = 0;
    vt_mag_span_end_coef = 5;
    vt_mag_span_max = vt_mag_span_end_coef*cntcModel.params.frictional.v_crit;
    
    vt_mag_span = linspace(vt_mag_span_min, vt_mag_span_max, vt_mag_nSamples);
    
    x = pro.cntc.vt_cntc_mag;
    y = pro.cntc.mu_eff;
    idx = (x > vt_mag_span_min) & (x <= vt_mag_span_max) & (y > eps);
    x_sel = x(idx);
    y_sel = y(idx);
    [x_unique, ia, ~] = unique(x_sel);
    [vt_mag_span_bysim, I] = sort(x_unique);
    % vt_mag_nSamples_bysimrec = length(vt_mag_span_bysim);
    mu_eff_bysim_sim = y_sel(ia(I));
    
    mu_eff_bysim_anly = cntcModel.cal_mu_eff(vt_mag_span_bysim)';
    mu_eff_ratio_bysim = vt_mag_span_bysim*0;
    for i = 1:length(vt_mag_span_bysim)
        if mu_eff_bysim_anly(i) > 10*eps
            mu_eff_ratio_bysim(i) = mu_eff_bysim_sim(i)./mu_eff_bysim_anly(i);
        end
    end
    
    if opt.showSupSource
        x_sup = pro_sup.cntc.vt_cntc_mag;
        y_sup = pro_sup.cntc.mu_eff;
        idx_sup = (x_sup > vt_mag_span_min) & (x_sup <= vt_mag_span_max) & (y_sup > eps);
        x_sel_sup = x_sup(idx_sup);
        y_sel_sup = y_sup(idx_sup);
        [x_unique_sup, ia_sup, ~] = unique(x_sel_sup);
        [vt_mag_span_bysim_sup, I_sup] = sort(x_unique_sup);
        % vt_mag_nSamples_bysimrec_sup = length(vt_mag_span_bysim_sup);
        mu_eff_bysim_sim_sup = y_sel_sup(ia_sup(I_sup));
        
        mu_eff_bysim_anly_sup = cntcModel.cal_mu_eff(vt_mag_span_bysim_sup)';
        mu_eff_ratio_bysim_sup = vt_mag_span_bysim_sup*0;
        for i = 1:length(vt_mag_span_bysim_sup)
            if mu_eff_bysim_anly_sup(i) > 10*eps
                mu_eff_ratio_bysim_sup(i) = mu_eff_bysim_sim_sup(i)./mu_eff_bysim_anly_sup(i);
            end
        end
    end
    
    legarr_custom = legarr;
    valid_plots = ones(1, length(legarr_custom), 'logical');
    hold on, grid on, box on
    title("Effective Coeffienct of friction (general)")
    if ~isempty(vt_mag_span_bysim)
        plot(vt_mag_span_bysim, mu_eff_bysim_sim, 'LineStyle','-.', 'LineWidth', 1.5)
    else
        valid_plots(1) = false;
        fprintf("%s  SIMULATION has not provided sufficient valid points to plot\n", srcname_main);
    end
    
    
    if opt.showSupSource
    if ~isempty(vt_mag_span_bysim)
        plot(vt_mag_span_bysim_sup, mu_eff_bysim_sim_sup, 'LineStyle','-.', 'LineWidth', 1.5)
    else
        valid_plots(2) = false;
        fprintf("%s  SIMULATION has not provided sufficient valid points to plot\n", srcname_sup);
    end
    end
    plot(vt_mag_span, cntcModel.cal_mu_eff(vt_mag_span), 'LineStyle', ':', "LineWidth", 2);
    
    plot(vt_mag_span, ones(vt_mag_nSamples, 1)*cntcModel.params.frictional.mu_dynamic, ...
        'LineStyle', ':', "LineWidth", 2)
    
    plot(vt_mag_span, ones(vt_mag_nSamples, 1)*cntcModel.params.frictional.mu_static,...
        'LineStyle', ':', "LineWidth", 2)
    plot(cntcModel.params.frictional.v_crit, cntcModel.cal_mu_eff(cntcModel.params.frictional.v_crit), ...
        "Marker","o")
    
    legarr_custom = legarr(valid_plots);
    legend([legarr_custom(:); "Analytic"; "\mu_d"; "\mu_s"; "v_{crit}"] )
    ylim padded
    ylabel("\mu_{eff}")
    xlabel("Relative Tangential Velocity [0, " + num2str(vt_mag_span_end_coef) + "*vt_crit]")

end

if visconfig.cntc.show_fn_details
    figure("Name", "Normal Contcat Data", "NumberTitle", "off")
    subplot(3, 1, 1)
    hold on, grid on, box on
    title("Contact Signal")
    plot(timespan, pro.cntc.cntc_sig)
    if opt.showSupSource
        plot(timespan_sup, pro_sup.cntc.cntc_sig, "LineStyle","-.")
    end
    ylim padded
    
    subplot(3, 1, 2)
    hold on, grid on, box on
    title("Peneteration Depth")
    
    plot(timespan, pro.cntc.d_pen)
    if opt.showSupSource
        plot(timespan_sup, pro_sup.cntc.d_pen, "LineStyle","-.")
    end
    ylim padded
    ylabel("d_{pen} (m)")
    
    subplot(3, 1, 3)
    hold on, grid on, box on
    plot(timespan, pro.cntc.vn_cntc)
    if opt.showSupSource
        plot(timespan_sup, pro_sup.cntc.vn_cntc, "LineStyle","-.")
    end
    
    legend(legarr)
    ylim padded
    ylabel("v_n (m/s)")
    xlabel("Time (s)")
    
    
    % figure("Name", "smoothing function", "NumberTitle", "off")
    % hold on, grid on, box on
    % title("Smoothing Function")
    % d_pen_nSamples = 1e3 + 2;
    % d_pen_span = linspace(0, 5*cntcModel.params.normal.w, d_pen_nSamples);
    % plot(d_pen_span, cntcModel.smoothing(d_pen_span, cntcModel.params.normal.w))
    % plot(cntcModel.params.normal.w, cntcModel.smoothing(cntcModel.params.normal.w, cntcModel.params.normal.w), ...
    %     "Marker", "o")
    % legend("func",  "w_{transition}")
    % ylim padded
    % ylabel("s")
    % xlabel("Peneteration Depth (m)")
end

end
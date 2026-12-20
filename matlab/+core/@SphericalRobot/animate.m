function animate(obj, simdata, options)
arguments
    obj 
    simdata 
    options.speed = 1;
    options.show_des_path = true
end
    params = obj.params.robot;
    
speed = options.speed;


fig = figure("Name", "Sphere Animation", "NumberTitle", "off");
axis equal
grid on, hold on, box on

view(3)
xlabel('X'), ylabel('Y'), zlabel('Z')

utils.plot_ground()
title_handle = title("");


start_wall_time = tic;
last_shown_step = 0;

% Plot static elements once

geodata = obj.get_geodata(simdata, 1);
sphere_ha = plot_sphere(geodata.r_oSphr, geodata.R_sphr);
handles_ha = plot_handles(geodata.hndl);

if options.show_des_path
    plot3(simdata.sen.ctrl.p_trck_ref(:, 1), ...
          simdata.sen.ctrl.p_trck_ref(:, 2), ...
          simdata.sen.ctrl.p_trck_ref(:, 3), "LineStyle", ':')

    plot3(simdata.sen.sphr.dof.lin.kin.pos(:, 1), ...
          simdata.sen.sphr.dof.lin.kin.pos(:, 2), ...
          simdata.sen.sphr.dof.lin.kin.pos(:, 3), "LineStyle", '--')    
end


for iStep = 2:simdata.N
    if ~isvalid(fig)
        break
    end
    
    % Calculate target simulation time based on real time and speed factor
    elapsed_wall_time = toc(start_wall_time);
    target_sim_time = elapsed_wall_time * speed;
    
    % Find closest time index in simdata.timespan
    [~, iStep_real] = min(abs(simdata.timespan - target_sim_time));
    iStep_real = max(1, min(iStep_real, simdata.N));
    
    % Skip if same as previous frame
    if iStep_real == last_shown_step
        drawnow
        continue
    end
    last_shown_step = iStep_real;

    for k = 1:numel(sphere_ha)
        if isgraphics(sphere_ha{k})
            delete(sphere_ha{k});
        end
    end
    
    for k = 1:numel(handles_ha)
        if isgraphics(handles_ha{k})
            delete(handles_ha{k});
        end
    end
        
    % Update title with actual simulation time
    set(title_handle, 'String', "T=" + num2str(simdata.timespan(iStep_real)) + " / " + num2str(simdata.timespan(end)))
    
    % Get and plot new dynamic data
    geodata = obj.get_geodata(simdata, iStep_real);
    sphere_ha = plot_sphere(geodata.r_oSphr, geodata.R_sphr);
    handles_ha = plot_handles(geodata.hndl);
    
    pause(0.1)
    drawnow
end



    function sphr_ha = plot_sphere(r_oSphr, R_sphr)
        [X,Y,Z] = sphere(30);
        [X, Y, Z] = T(X*params.sphr.rad, Y*params.sphr.rad, Z*params.sphr.rad, R_sphr, r_oSphr);
        sh1 = surf(X, Y, Z, 'FaceAlpha', 0.6, 'EdgeColor', 'none');
    
        [X,Y,Z] = cylinder(0.02,20);
        [X, Y, Z] = T(X*0.2, Y*0.2, Z*params.sphr.rad, R_sphr*rotation.Ry(pi/2), r_oSphr);
        sh2 = surf(X, Y, Z,'FaceColor', 'r', 'EdgeColor', 'none');
    
        [X,Y,Z] = cylinder(0.02,20);
        [X, Y, Z] = T(X*0.2, Y*0.2, Z*params.sphr.rad, R_sphr*rotation.Rx(-pi/2), r_oSphr);
        sh3 = surf(X, Y, Z,'FaceColor', 'g', 'EdgeColor', 'none');
    
        [X,Y,Z] = cylinder(0.02,20);
        [X, Y, Z] = T(X*0.2, Y*0.2, Z*params.sphr.rad, R_sphr, r_oSphr);
        sh4 = surf(X, Y, Z,'FaceColor', 'b', 'EdgeColor', 'none');
        
        sphr_ha = {sh1, sh2, sh3, sh4};
    end
    
    
    function hndl_ha = plot_handles(hndl_arr)
        hndl_ha = cell(1, length(hndl_arr));
        for iHndl = 1:length(hndl_arr)
            hndl = hndl_arr(iHndl);
            [X,Y,Z] = brick( hndl.dim, "Left");
            [X, Y, Z] = T(X, Y, Z, hndl.R_base, hndl.r_o);
            hndl_ha{iHndl} = surf(X,Y,Z,'FaceColor',[0.5 0.5 0.5]);
        end


        % [X,Y,Z] = brick( params.lHdl.dim, "Left");
        % r = r_oSphr_fGlbl + R_sphr*params.assm.r_oLHdl_rel_oSphr;
        % [X, Y, Z] = T(X, Y, Z, R_lhdl, r);
        % surf(X,Y,Z,'FaceColor',[0.5 0.5 0.5])
        % 
        % r = r_oSphr_fGlbl + R_sphr*params.assm.r_oRHdl_rel_oSphr;
        % [X,Y,Z] = brick( params.rHdl.dim, "Right");
        % [X, Y, Z] = T(X, Y, Z, R_rhdl, r);
        % surf(X,Y,Z,'FaceColor',[0.5 0.5 0.5])        
    end
    
        

    function [X,Y,Z] = brick(dim, side)
        a = 1;
        b = 1;
        c = 1;
        X = [-a a a -a; -a a a -a]/2;
        Y = [-b -b b b; -b -b b b]/2;
        Z = [-c -c -c -c; c c c c]/2;
        R =  rotation.Rx(pi/2);
        switch side
            case "Right"
                R = R*rotation.Rz(pi);
            case "Left"
            otherwise
                error("Wrong argument")
        end
        [X, Y, Z] = T(X, Y, Z, R, [0; 0; 0]);
        X = dim(1)*X;
        Y = dim(2)*Y;
        Z = dim(3)*Z - dim(3)/2;
    end

end


function [X, Y, Z] = T(X, Y, Z, R, c)
    pts = R*[X(:)';Y(:)';Z(:)'];
    X = reshape(pts(1,:),size(X)) + c(1);
    Y = reshape(pts(2,:),size(Y)) + c(2);
    Z = reshape(pts(3,:),size(Z)) + c(3);
end
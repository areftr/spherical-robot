function loadSimParams(obj)
    R_XYZ_fun = rotation.R_from_seq('xyz');
    params = obj.params;

    sim = utils.StructHandle(["Tf", "ts_Max", "init", "ts_rec", "odeopt"]);
    sim.Tf = 10;
    sim.ts_Max = 1e-3;
    sim.odeopt = odeset('MaxStep', 1e-2);

    
    init = utils.StructHandle(["sjnt", "hjnt", "x"]);
    
     % Sphere origin global translation (m)
    init.sjnt.lin.pos = [
        0;
        0;
        params.robot.sphr.rad;
        ];

    % Sphere frame orientation
    init.sjnt.rot.pos = R_XYZ_fun( 0*(pi/180), 0*(pi/180), 0*(pi/180));

    for iHndl = 1:params.robot.nHndl
        % Handle Joint Angle (rad)
        init.hjnt(iHndl).pos = 0*(pi/180);
    end

    
    % Sphere origin global translational velocity (m/s)
    init.sjnt.lin.vel = [ 
             0;
             0;
             0;
         ];
    
    % Sphere origin global rotational velocity (m/s)
    init.sjnt.rot.vel = [
            -init.sjnt.lin.vel(2)/params.robot.sphr.rad;
            init.sjnt.lin.vel(1)/params.robot.sphr.rad;
            0.
        ];

    % Handle Joint Velocity (m/s)
    for iHndl = 1:params.robot.nHndl        
        % Handle Joint Velocity (rad/s)
        init.hjnt(iHndl).vel = 0*(pi/180);
    end
    sim.init = init;

    %% Assignment
    params.sim = sim;
end
function loadEnvParams(obj)
    env = utils.StructHandle(["g", "baseSurface", "obstacle", ]);

    %% Base Parameters
    env.g = 9.80665;

    %% Ground Parameters

    switch obj.config.env.baseSurface
        case core.contact.enums.SurfaceType.FlatLevel
            dim_x = 4; % (m) ground length
            dim_y = 5; % (m) ground width
            dim_z = 0.2; % (m) ground tickness            
            env.baseSurface = ... 
                core.contact.CubicSurface([0; 0; -dim_z/2], [dim_x, dim_y, dim_z]);
            
        otherwise
            error("Undefined or Unimplemented")
    end


    %% Obstacle Parameters
    switch  obj.config.env.obstacle
        case "NoObstacle"
            env.obstacle = [];
        case "RandomGenerate"
            env.obstacle = [
                core.contact.CubicSurface([-0.5; 2], [0.2; 0.3; 0.7]);
                core.contact.CubicSurface([1.5; 1], [0.5; 0.5; 1]);
                core.contact.CubicSurface([0; 0.8], [0.7; 0.3; 0.6]);
                ];
        case "Custom"
            error("Not Implemented")
        otherwise
            error("Undefined obstacle configuration")
    end

    %% Assignment
    obj.params.env = env;
end


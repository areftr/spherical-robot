function checkInitialCond(obj, opt)
    arguments
        obj
        opt.normByIdealRotation (1, 1) logical = False
        opt.tangByIdealRotation   (1, 1) logical = False 
    end

    init = obj.params.sim.init;
    if opt.normByIdealRotation || (obj.config.env.baseSurfaceContact == "IdealRotation")
        if init.sjnt.lin.pos(3) ~= obj.params.robot.sphr.rad
            fprintf("Sphere Frame Origin Z-coordinate position is not sphere radius. Fixed.\n")
            init.sjnt.lin.pos(3) = obj.params.robot.sphr.rad;
        end
        if init.sjnt.lin.vel(3) ~= 0
            fprintf("Sphere Frame Origin Z-coordinate velocity is not zero. Fixed.\n")
            init.sjnt.lin.vel(3) = 0;
        end
    end
    if opt.tangByIdealRotation || (obj.config.env.baseSurfaceContact == "IdealRotation")
        if init.sjnt.lin.vel(1) ~= init.sjnt.rot.vel(2)*obj.params.robot.sphr.rad
            fprintf("Sphere Frame Origin velocity X-coordinate violating ideal rotation. Fixed.\n")
            init.sjnt.rot.vel(2) = init.sjnt.lin.vel(1)/obj.params.robot.sphr.rad;
        end
        if init.sjnt.lin.vel(2) ~= -init.sjnt.rot.vel(1)*obj.params.robot.sphr.rad
            fprintf("Sphere Frame Origin velocity Y-coordinate violating ideal rotation. Fixed.\n")
            init.sjnt.rot.vel(1) = -init.sjnt.lin.vel(2)*obj.params.robot.sphr.rad;
        end
    end
end
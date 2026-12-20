function SetAutoInitCond(obj, opt)
    arguments
        obj
        opt.type   string {mustBeMember(opt.type, ...
                    ["AllForCheck", "OnRefrencePath"])} = "AllForCheck"     
    end
    R_XYZ_fun = rotation.R_from_seq('xyz');
    params = obj.params;
    switch opt.type
        case "AllForCheck"
       
        params.sim.init.sjnt.rot.pos = R_XYZ_fun( 20.*(pi/180), 40.*(pi/180), 0.*(pi/180));                
        params.sim.init.sjnt.lin.vel = [ 
            0.5;
            -0.1;
             0.2;
             ];

            if obj.config.env.baseSurfaceContact == "IdealRotation"
                params.sim.init.sjnt.lin.pos = [
                    0.4;
                    -0.5;
                    params.robot.sphr.rad;
                ];
                
                params.sim.init.sjnt.rot.vel = [
                    -params.sim.init.sjnt.lin.vel(2)/params.robot.sphr.rad;
                    params.sim.init.sjnt.lin.vel(1)/params.robot.sphr.rad;
                    -0.1
                ];
            else

                d_pen = 1e-6;
                v_cntc = [0.01; -0.01; 0];
                params.sim.init.sjnt.lin.pos = [
                    0.4;
                    -0.5;
                    params.robot.sphr.rad - d_pen;
                ];
                
                params.sim.init.sjnt.rot.vel = [
                    -(params.sim.init.sjnt.lin.vel(2) + v_cntc(2))/params.robot.sphr.rad;
                    (params.sim.init.sjnt.lin.vel(1) + v_cntc(1))/params.robot.sphr.rad;
                    v_cntc(3)
                ];

            end

            for iShndl = 1:params.robot.nShndl
                params.sim.init.hjnt(iShndl).pos = (45.)*(pi/180) + (10.)*iShndl*(pi/180);
                params.sim.init.hjnt(iShndl).vel = (1.)*(2*pi) + (0.1)*iShndl*(2*pi);
            end
            
            
            for iDhndl = 1:params.robot.nDhndl
                idx1 = params.robot.nShndl + 2*params.robot.nDhndl - 1;
                idx2 = params.robot.nShndl + 2*params.robot.nDhndl;
            
                params.sim.init.hjnt(idx1).pos = (50.)*(pi/180) + (15.)*idx1*(pi/180);
                params.sim.init.hjnt(idx1).vel = (1.5)*(2*pi) + (0.2)*idx1*(2*pi);
            
                params.sim.init.hjnt(idx2).pos = (60.)*(pi/180) + (20.)*idx2*(pi/180);
                params.sim.init.hjnt(idx2).vel = (-1.5)*(2*pi) + (0.3)*idx2*(2*pi);
            end


        case "OnRefrencePath"
            error("Unimplemented")
    
        otherwise
            error("Internal error")
    end
end
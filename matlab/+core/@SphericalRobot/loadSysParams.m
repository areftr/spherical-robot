function loadSysParams(obj)
    sys = utils.StructHandle(["n", "plant", "ctrl"]);
    params = obj.params;
    %% Contoller Parameters

    sys.plant.nu = params.robot.nHndl;
    sys.plant.np = 7 + params.robot.nHndl;
    sys.plant.nv = 6 + params.robot.nHndl;
    sys.plant.n = sys.plant.np + sys.plant.nv;
    sys.ctrl.n = params.ctrl.n;

    sys.n = sys.plant.n + sys.ctrl.n;

    
    %% Assignment
    obj.params.sys = sys;

end
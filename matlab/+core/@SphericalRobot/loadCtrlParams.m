function loadCtrlParams(obj)
    ctrl = struct();

    %% Contoller Parameters
    ctrl.n = 2;
    ctrl.nt = 2; % Number of tracking positions
    ctrl.ns = 2; % Number of sliding surfaces

    ctrl.q1 = 3*ones(ctrl.nt, 1);
    ctrl.q2 = 5*ones(ctrl.nt, 1);
    ctrl.delta = 2*ones(ctrl.nt, 1);
    ctrl.gamma = 2*ones(ctrl.nt, 1)*0.01;
    ctrl.lambda = 1*ones(ctrl.nt, 1)*0.02;
    ctrl.beta = 2*ones(ctrl.nt, 1);
    ctrl.eta = 1*ones(ctrl.nt, 1)*0.01;    

    ctrl.k = 2*ones(ctrl.nt, 1);
    ctrl.kb1 = 8*ones(ctrl.nt, 1);
    ctrl.kb2 = 8*ones(ctrl.nt, 1);

    ctrl.kc1 = 8*ones(ctrl.nt, 1);
    ctrl.kc2 = 8*ones(ctrl.nt, 1);

    %% Reference Path Parameters
    ctrl.ref.path_rad = 10; % (m)

    %% Assignment
    obj.params.ctrl = ctrl;

end


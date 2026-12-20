function [p_trck_ref, v_trck_ref, a_trck_ref] = gen_kin_tar_ref(t, params)
    
    %% Sphere linear
    sphr_rad = params.robot.sphr.rad;

    path_rad = params.ctrl.ref.path_rad;

    omega_ref = 2*pi*0.2;
    r_oSphr_ref = [cos(omega_ref*t)*path_rad; sin(omega_ref*t)*path_rad; sphr_rad];
    v_oSphr_ref = [-sin(omega_ref*t)*path_rad; cos(omega_ref*t)*path_rad; 0];
    a_oSphr_ref = [-cos(omega_ref*t)*path_rad; -sin(omega_ref*t)*path_rad; 0];
    
    
   % 
   % delta_p_trajsec1 = 1;
   % delta_p_trajsec2 = 2;
   % T_trajsec1 = 5;
   % T_trajsec2 = 10;
   % 
   % 
   %  if t >= 0 && t < T_trajsec1
   %      [p, v, a] = finite_traj(t, delta_p_trajsec1, T_trajsec1);
   % 
   %      r_oSphr_ref = [p; 0; sphr_rad];
   %      v_oSphr_ref = [v; 0; 0];
   %      a_oSphr_ref = [a; 0; 0];
   %  elseif t >= T_trajsec1 && t < T_trajsec2
   %      [p, v, a] = finite_traj(t - T_trajsec1, delta_p_trajsec2, T_trajsec2 - T_trajsec1);     
   %      r_oSphr_ref = [delta_p_trajsec1; p; sphr_rad];
   %      v_oSphr_ref = [0; v; 0];
   %      a_oSphr_ref = [0; a; 0];
   %  else
   %      k = 0.2;
   %      direc = 0.2;
   %      [px, vx, ax] = infinite_traj(t - T_trajsec2, k);
   %      [py, vy, ay] = infinite_traj(t - T_trajsec2, k);
   %      r_oSphr_ref = [delta_p_trajsec1 + px; delta_p_trajsec2 + direc*py; sphr_rad];
   %      v_oSphr_ref = [vx; direc*vy; 0];
   %      a_oSphr_ref = [ax; direc*ay; 0];
   %  end
  

    % k = 0.02;
    % r_oSphr_ref = [k*t.^2; k*t.^2; sphr_rad];
    % v_oSphr_ref = [2*k*t; 2*k*t; 0];
    % a_oSphr_ref = [2*k; 2*k; 0];

    % k = 1e-2;
    % r_oSphr_ref = [0; k*t.^2; sphr_rad];
    % v_oSphr_ref = [0; 2*k*t; 0];
    % a_oSphr_ref = [0; 2*k; 0]; 

    % %% Sphr Angular
    % R_sphr_des = eye(3);
    % quat_sphr_des = rotm2quat(R_sphr_des)';
    % omega_sphr_des_fSphr = zeros(3, 1);
    % alpha_sphr_des_fSphr = zeros(3, 1);

    % %% Handles
    % A_lmtr = 0.1;
    % f_lmtr = 0.7;
    % theta_lmtr_des = A_lmtr*sin(2*pi*f_lmtr*t);
    % omega_lmtr_des = A_lmtr*(2*pi*f_lmtr)*cos(2*pi*f_lmtr*t);
    % alpha_lmtr_des = -A_lmtr*(2*pi*f_lmtr)^2*sin(2*pi*f_lmtr*t);
    % 
    % A_rmtr = 0.2;
    % f_rmtr = 0.6;
    % theta_rmtr_des = A_rmtr*sin(2*pi*f_rmtr*t);
    % omega_rmtr_des = A_rmtr*(2*pi*f_rmtr)*cos(2*pi*f_rmtr*t);
    % alpha_rmtr_des = -A_rmtr*(2*pi*f_rmtr)^2*sin(2*pi*f_rmtr*t);

    
    %% Gather
    p_trck_ref = [
        r_oSphr_ref;
        % quat_sphr_des;
        % theta_lmtr_des;
        % theta_rmtr_des
        ];
    v_trck_ref = [
        v_oSphr_ref;
        % omega_sphr_des_fSphr;
        % omega_lmtr_des;
        % omega_rmtr_des
        ];
    
    a_trck_ref = [
        a_oSphr_ref;
        % alpha_sphr_des_fSphr;
        % alpha_lmtr_des;
        % alpha_rmtr_des
        ];
end

function [p, v, a] = finite_traj(t, delta_p, T)
    tau = t / T;
    p = delta_p*(10*tau.^3 - 15*tau.^4 + 6*tau.^5);
    v = (delta_p/T) * (30*tau.^2 - 60*tau.^3 + 30*tau.^4);
    a = (delta_p/T^2) * (60*tau - 180*tau.^2 + 120*tau.^3);
end

function [p, v, a] = infinite_traj(t, k)
    a = k * t;
    v = 0.5 * k * t.^2;
    p = (1/6) * k * t.^3;
end
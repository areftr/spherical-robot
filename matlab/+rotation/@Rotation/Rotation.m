classdef Rotation < handle
    properties
        Matrix
    end
    methods
        function obj = Rotation(var, options)
            arguments (Repeating)
                var                
            end
            arguments
                options.Method {mustBeMember(options.Method, ...
                    {'euler', 'quat', 'R', 'rodriquez'})} = 'Euler'                             
            end
            obj.parse_inputs(var, options)
        end
        parse_inputs(obj, var, options)
    end
    methods (Static)
        function Rot = get_rotmat
            roll = @(phi) ...
                      [1 0            0;
                       0 cos(phi) -sin(phi);
                       0 sin(phi)  cos(phi)];
            pitch = @(theta)  ...
                       [cos(theta) 0 sin(theta);
                        0              1  0;
                       -sin(theta) 0 cos(theta)];
            yaw = @(psi) ...
                     [cos(psi) -sin(psi) 0;
                      sin(psi)  cos(psi) 0;
                      0             0          1];
            Rot = @(phi, theta, psi) roll(phi)*pitch(theta)*yaw(psi);
        end
    end
end
        
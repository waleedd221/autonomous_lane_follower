classdef Sys_VehiclePlant4WD < matlab.System
    % 4WD Skid-Steer Vehicle Plant (Kinematics + Motor Lag + Lateral Tire Slip)

    properties (Nontunable)
        TaskID = 2
    end

    properties (Access = private)
        P
        State
    end

    methods (Access = protected)
        function setupImpl(obj)
            obj.P = robot_params(obj.TaskID);
            obj.State = [obj.P.init_pose; 0.0; 0.0];
        end

        function resetImpl(obj)
            obj.State = [obj.P.init_pose; 0.0; 0.0];
        end

        function [true_world_pose, dphi_wheels, true_rates] = stepImpl(obj, cmd_v, cmd_omega)
            [obj.State, dphi_L, dphi_R] = vehicle_plant_step(obj.State, cmd_v, cmd_omega, obj.P);
            true_world_pose = obj.State(1:3);
            dphi_wheels = [dphi_L; dphi_R];
            true_rates = obj.State(4:5);
        end

        function [s1, s2, s3] = getOutputSizeImpl(~)
            s1 = [3 1]; s2 = [2 1]; s3 = [2 1];
        end
        function [t1, t2, t3] = getOutputDataTypeImpl(~)
            t1 = 'double'; t2 = 'double'; t3 = 'double';
        end
        function [c1, c2, c3] = isOutputComplexImpl(~)
            c1 = false; c2 = false; c3 = false;
        end
        function [f1, f2, f3] = isOutputFixedSizeImpl(~)
            f1 = true; f2 = true; f3 = true;
        end
    end
end

classdef Sys_WheelOdometry < matlab.System
    % Raw 4WD Differential-Drive Wheel Odometry (RK2 Midpoint Integration)

    properties (Nontunable)
        TaskID = 2
    end

    properties (Access = private)
        P
        Odom
    end

    methods (Access = protected)
        function setupImpl(obj)
            obj.P = robot_params(obj.TaskID);
            obj.resetOdom();
        end

        function resetImpl(obj)
            obj.resetOdom();
        end

        function resetOdom(obj)
            obj.Odom.x = 0.0;
            obj.Odom.y = 0.0;
            obj.Odom.yaw = 0.0;
            obj.Odom.vx = 0.0;
            obj.Odom.wz = 0.0;
            obj.Odom.distance = 0.0;
        end

        function [odom_world_pose, wheel_twist] = stepImpl(obj, enc_dphi)
            obj.Odom = wheel_odometry_step(obj.Odom, enc_dphi(1), enc_dphi(2), obj.P);
            c0 = cos(obj.P.init_pose(3));
            s0 = sin(obj.P.init_pose(3));
            wx = obj.P.init_pose(1) + c0 * obj.Odom.x - s0 * obj.Odom.y;
            wy = obj.P.init_pose(2) + s0 * obj.Odom.x + c0 * obj.Odom.y;
            wyaw = wrap_to_pi(obj.P.init_pose(3) + obj.Odom.yaw);
            odom_world_pose = [wx; wy; wyaw];
            wheel_twist = [obj.Odom.vx; obj.Odom.wz];
        end

        function [s1, s2] = getOutputSizeImpl(~)
            s1 = [3 1]; s2 = [2 1];
        end
        function [t1, t2] = getOutputDataTypeImpl(~)
            t1 = 'double'; t2 = 'double';
        end
        function [c1, c2] = isOutputComplexImpl(~)
            c1 = false; c2 = false;
        end
        function [f1, f2] = isOutputFixedSizeImpl(~)
            f1 = true; f2 = true;
        end
    end
end

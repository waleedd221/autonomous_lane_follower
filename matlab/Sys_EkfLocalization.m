classdef Sys_EkfLocalization < matlab.System
    % 5-State Planar Extended Kalman Filter (Wheel Odometry + MPU6050 IMU Fusion)

    properties (Nontunable)
        TaskID = 2
    end

    properties (Access = private)
        P
        Ekf
    end

    methods (Access = protected)
        function setupImpl(obj)
            obj.P = robot_params(obj.TaskID);
            obj.resetEkf();
        end

        function resetImpl(obj)
            obj.resetEkf();
        end

        function resetEkf(obj)
            obj.Ekf.x = zeros(5, 1);
            obj.Ekf.P = diag([1e-3, 1e-3, 1e-3, 0.05, 0.05]);
            obj.Ekf.distance = 0.0;
        end

        function [ekf_world_pose, ekf_odom_pose, ekf_v, dist_traveled] = stepImpl(obj, wheel_twist, imu_meas)
            obj.Ekf = ekf_localization_step(obj.Ekf, wheel_twist(1), wheel_twist(2), imu_meas(1), imu_meas(2), obj.P);
            c0 = cos(obj.P.init_pose(3));
            s0 = sin(obj.P.init_pose(3));
            ex = obj.P.init_pose(1) + c0 * obj.Ekf.x(1) - s0 * obj.Ekf.x(2);
            ey = obj.P.init_pose(2) + s0 * obj.Ekf.x(1) + c0 * obj.Ekf.x(2);
            eyaw = wrap_to_pi(obj.P.init_pose(3) + obj.Ekf.x(3));

            ekf_world_pose = [ex; ey; eyaw];
            ekf_odom_pose  = obj.Ekf.x(1:3);
            ekf_v          = obj.Ekf.x(4);
            dist_traveled  = obj.Ekf.distance;
        end

        function [s1, s2, s3, s4] = getOutputSizeImpl(~)
            s1 = [3 1]; s2 = [3 1]; s3 = [1 1]; s4 = [1 1];
        end
        function [t1, t2, t3, t4] = getOutputDataTypeImpl(~)
            t1 = 'double'; t2 = 'double'; t3 = 'double'; t4 = 'double';
        end
        function [c1, c2, c3, c4] = isOutputComplexImpl(~)
            c1 = false; c2 = false; c3 = false; c4 = false;
        end
        function [f1, f2, f3, f4] = isOutputFixedSizeImpl(~)
            f1 = true; f2 = true; f3 = true; f4 = true;
        end
    end
end

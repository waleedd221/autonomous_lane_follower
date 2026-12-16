classdef Sys_SensorSuite < matlab.System
    % Simulated Quadrature Wheel Encoders, MPU6050 IMU, and VL53L0X ToF Sensor

    properties (Nontunable)
        TaskID = 2
    end

    properties (Access = private)
        P
    end

    methods (Access = protected)
        function setupImpl(obj)
            obj.P = robot_params(obj.TaskID);
            rng(42);
        end

        function [enc_dphi, imu_meas, tof_range] = stepImpl(obj, true_world_pose, dphi_wheels, true_rates)
            full_state = [true_world_pose; true_rates];
            meas = sensor_suite_step(full_state, dphi_wheels(1), dphi_wheels(2), obj.P.right_lane_y, obj.P);
            enc_dphi  = [meas.dphi_L; meas.dphi_R];
            % IMU processor removes stationary gyro bias (mirrors imu_processor_node.py)
            imu_meas  = [meas.imu_yaw; meas.imu_wz - obj.P.imu_gyro_bias];
            tof_range = min(meas.tof_range, 10.0); % Finite cap for Simulink Scope display
        end

        function [s1, s2, s3] = getOutputSizeImpl(~)
            s1 = [2 1]; s2 = [2 1]; s3 = [1 1];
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

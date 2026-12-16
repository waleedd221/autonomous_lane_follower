classdef Sys_MissionStanley < matlab.System
    % ToF Obstacle-Triggered Lane-Switch Executive & Stanley Motion Controller

    properties (Nontunable)
        TaskID = 2
    end

    properties (Access = private)
        P
        Ctrl
    end

    methods (Access = protected)
        function setupImpl(obj)
            obj.P = robot_params(obj.TaskID);
            obj.resetCtrl();
        end

        function resetImpl(obj)
            obj.resetCtrl();
        end

        function resetCtrl(obj)
            obj.Ctrl.current_lane = 0;
            obj.Ctrl.target_y = obj.P.right_lane_y;
            obj.Ctrl.from_y = obj.P.right_lane_y;
            obj.Ctrl.switching = false;
            obj.Ctrl.switch_start_x = 0.0;
            obj.Ctrl.last_switch_end_x = -10.0;
            obj.Ctrl.confirm_count = 0;
            obj.Ctrl.switches_triggered = 0;
            obj.Ctrl.finished = false;
        end

        function [cmd_v, cmd_omega, y_ref] = stepImpl(obj, ekf_odom_pose, ekf_v, tof_range)
            ekf_struct.x = [ekf_odom_pose; ekf_v; 0.0];
            tof_val = tof_range;
            if tof_val >= 9.9
                tof_val = inf;
            end
            [obj.Ctrl, cmd_v, cmd_omega, y_ref, ~] = mission_stanley_step(obj.Ctrl, ekf_struct, tof_val, obj.P);
        end

        function [s1, s2, s3] = getOutputSizeImpl(~)
            s1 = [1 1]; s2 = [1 1]; s3 = [1 1];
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

classdef Sys_LiveVisualizer < matlab.System
    % Live 2D Bird's-Eye Vehicle Animator for Simulink (pops up when clicking Run!)

    properties (Nontunable)
        TaskID = 2
        RenderStride = 4
    end

    properties (Access = private)
        P
        Viz
        StepCount
        ShowGui
    end

    methods (Access = protected)
        function setupImpl(obj)
            obj.P = robot_params(obj.TaskID);
            obj.Viz = [];
            obj.StepCount = 0;
            % Only open interactive figure window when running in MATLAB/Simulink Desktop GUI
            obj.ShowGui = (usejava('desktop') && feature('ShowFigureWindows') ~= 0);
        end

        function stepImpl(obj, true_world_pose, odom_world_pose, ekf_world_pose, tof_range, cmd_omega)
            obj.StepCount = obj.StepCount + 1;
            if ~obj.ShowGui
                return;
            end
            if mod(obj.StepCount, obj.RenderStride) ~= 1
                return;
            end
            t = (obj.StepCount - 1) * obj.P.dt;
            if abs(cmd_omega) > 0.12
                status_txt = 'SWITCHING LANES';
            elseif true_world_pose(2) > 0
                status_txt = 'LEFT LANE';
            else
                status_txt = 'RIGHT LANE';
            end
            obj.Viz = draw_car_frame(obj.Viz, obj.P, t, ...
                true_world_pose, odom_world_pose, ekf_world_pose, ...
                tof_range, cmd_omega, status_txt, true);
            drawnow limitrate;
        end
    end
end

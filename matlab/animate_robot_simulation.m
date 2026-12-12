function animate_robot_simulation(task_id, playback_speed, save_mp4)
%ANIMATE_ROBOT_SIMULATION Watch the 4WD autonomous car execute Task 1 or Task 2 live!
%
%   Usage in MATLAB Command Window:
%     animate_robot_simulation(2)              % Watch Task 2 (Obstacle Avoidance) live
%     animate_robot_simulation(1)              % Watch Task 1 (10 m Lane Following) live
%     animate_robot_simulation(2, 1.5, true)   % Also record MP4 video into figures/

    if nargin < 1, task_id = 2; end
    if nargin < 2, playback_speed = 1.5; end
    if nargin < 3, save_mp4 = false; end

    this_dir = fileparts(mfilename('fullpath'));
    addpath(this_dir);

    res = simulate_task(task_id, 42);
    P = res.P;
    N = length(res.t);

    % Render every 3rd physics step (~16.7 FPS animation -> smooth real-time playback)
    stride = 3;
    frame_dt = (stride * P.dt) / max(playback_speed, 0.25);

    vw = [];
    if save_mp4
        fig_dir = fullfile(this_dir, 'figures');
        if ~exist(fig_dir, 'dir'), mkdir(fig_dir); end
        mp4_path = fullfile(fig_dir, sprintf('matlab_task%d_car_simulation.mp4', task_id));
        vw = VideoWriter(mp4_path, 'MPEG-4');
        vw.FrameRate = round(1.0 / (stride * P.dt));
        vw.Quality = 95;
        open(vw);
    end

    show_win = feature('ShowFigureWindows') ~= 0;
    viz = [];

    for k = 1:stride:N
        if ~isempty(viz) && (~isvalid(viz.fig))
            break; % User closed the window early
        end

        % Determine human-readable mission phase for HUD
        y_true = res.true_pose(k, 2);
        if task_id == 1
            status_txt = 'LANE KEEPING';
        elseif k == N || res.true_pose(k, 1) >= P.finish_x - 0.05
            status_txt = 'FINISHED!';
        elseif abs(res.ref(k, 2)) > 0.02
            if res.ref(k, 2) > 0
                status_txt = 'SWITCHING LEFT!';
            else
                status_txt = 'SWITCHING RIGHT!';
            end
        elseif y_true > 0
            status_txt = 'LEFT LANE';
        else
            status_txt = 'RIGHT LANE';
        end

        viz = draw_car_frame(viz, P, res.t(k), ...
            res.true_pose(k,:)', res.odom_pose(k,:)', res.ekf_pose(k,:)', ...
            res.tof(k), res.cmd(k,2), status_txt, show_win);

        drawnow;

        if save_mp4
            img = getframe(viz.fig).cdata;
            img = img(1:2*floor(size(img,1)/2), 1:2*floor(size(img,2)/2), :);
            writeVideo(vw, img);
            if task_id == 2 && abs(res.t(k) - 8.4) < (stride * P.dt)
                exportgraphics(viz.fig, fullfile(fig_dir, 'matlab_task2_live_car_view.png'), 'Resolution', 170);
            end
        elseif show_win
            pause(frame_dt);
        end
    end

    % Ensure final finish-line frame is drawn
    if isempty(viz) || isvalid(viz.fig)
        viz = draw_car_frame(viz, P, res.t(end), ...
            res.true_pose(end,:)', res.odom_pose(end,:)', res.ekf_pose(end,:)', ...
            res.tof(end), 0.0, 'FINISHED!', show_win);
        drawnow;
        if save_mp4
            img = getframe(viz.fig).cdata;
            img = img(1:2*floor(size(img,1)/2), 1:2*floor(size(img,2)/2), :);
            for extra = 1:15
                writeVideo(vw, img);
            end
        end
    end

    if save_mp4
        close(vw);
        fprintf('Saved simulation video: %s\n', mp4_path);
    end
end

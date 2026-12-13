function viz = draw_car_frame(viz, P, t, true_p, odom_p, ekf_p, tof_r, cmd_w, status_txt, force_visible)
%DRAW_CAR_FRAME Creates or updates the 2-panel live 4WD autonomous car animation.
%   Top panel   : Close-up Follow-Camera showing 4-wheel car, ToF laser cone,
%                 drifting Wheel-Odometry ghost car, and locked 2D EKF estimate.
%   Bottom panel: Full 10 m track overview minimap with growing trajectories.

    if nargin < 10
        force_visible = true;
    end

    if isempty(viz) || ~isfield(viz, 'fig') || ~isvalid(viz.fig)
        vis_flag = 'off';
        if force_visible
            vis_flag = 'on';
        end
        viz.fig = figure('Name', sprintf('MCT443s Autonomous Robot Simulation - Task %d', P.task_id), ...
            'NumberTitle', 'off', 'Color', 'w', 'Visible', vis_flag, ...
            'Position', [90, 70, 1180, 760]);

        tl = tiledlayout(viz.fig, 5, 1, 'TileSpacing', 'compact', 'Padding', 'compact');

        %% Top Panel (3/5 height): Close-Up Follow Camera
        viz.ax_cam = nexttile(tl, [3 1]);
        hold(viz.ax_cam, 'on'); grid(viz.ax_cam, 'on');
        axis(viz.ax_cam, 'equal');
        draw_road_and_obstacles(viz.ax_cam, P);

        % Trails in follow-cam
        viz.tr_true1 = plot(viz.ax_cam, NaN, NaN, 'k-', 'LineWidth', 1.8, 'DisplayName', 'True Path');
        viz.tr_odom1 = plot(viz.ax_cam, NaN, NaN, '--', 'Color', [0.92 0.45 0.0], 'LineWidth', 1.8, 'DisplayName', 'Wheel Odom (Slip Drift)');
        viz.tr_ekf1  = plot(viz.ax_cam, NaN, NaN, '-', 'Color', [0.08 0.68 0.30], 'LineWidth', 2.0, 'DisplayName', 'YOUR 2D EKF Estimate');

        % ToF Laser Cone patch
        viz.tof_patch = patch(viz.ax_cam, NaN, NaN, [0.1 0.8 0.95], ...
            'FaceAlpha', 0.25, 'EdgeColor', [0.05 0.6 0.8], 'LineWidth', 1.2, 'DisplayName', 'VL53L0X ToF Cone');

        % Ghost outline for Wheel Odometry (orange dashed chassis)
        viz.odom_ghost = patch(viz.ax_cam, 'XData', NaN, 'YData', NaN, 'FaceColor', 'none', ...
            'EdgeColor', [0.92 0.45 0.0], 'LineStyle', '--', 'LineWidth', 2.0, 'DisplayName', 'Wheel Odom Ghost Car');

        % True 4-Wheel Car (Chassis + 4 Tires + Camera/Hood Arrow)
        viz.tires = gobjects(4, 1);
        for w = 1:4
            viz.tires(w) = patch(viz.ax_cam, NaN, NaN, [0.16 0.17 0.19], ...
                'EdgeColor', 'k', 'LineWidth', 1.0, 'HandleVisibility', 'off');
        end
        viz.chassis = patch(viz.ax_cam, NaN, NaN, [0.16 0.44 0.84], ...
            'EdgeColor', [0.06 0.20 0.45], 'LineWidth', 1.6, 'DisplayName', 'True 4WD Robot');
        viz.hood = patch(viz.ax_cam, NaN, NaN, [0.85 0.93 1.0], ...
            'EdgeColor', [0.06 0.20 0.45], 'LineWidth', 1.0, 'HandleVisibility', 'off');

        % EKF Estimated Car frame (crisp green outline)
        viz.ekf_ghost = patch(viz.ax_cam, 'XData', NaN, 'YData', NaN, 'FaceColor', 'none', ...
            'EdgeColor', [0.05 0.72 0.28], 'LineWidth', 2.3, 'DisplayName', '2D EKF Estimated Car');

        xlabel(viz.ax_cam, 'Track X [m]');
        ylabel(viz.ax_cam, 'Lateral Y [m]');
        viz.hud_title = title(viz.ax_cam, 'Initializing...', 'FontSize', 11.5, 'FontWeight', 'bold');
        legend(viz.ax_cam, 'Location', 'northeast', 'NumColumns', 3, 'FontSize', 8.5);

        %% Bottom Panel (2/5 height): Full 10 m Track Overview Minimap
        viz.ax_map = nexttile(tl, [2 1]);
        hold(viz.ax_map, 'on'); grid(viz.ax_map, 'on');
        draw_road_and_obstacles(viz.ax_map, P);

        viz.tr_true2 = plot(viz.ax_map, NaN, NaN, 'k-', 'LineWidth', 2.0, 'DisplayName', 'True Trajectory');
        viz.tr_odom2 = plot(viz.ax_map, NaN, NaN, '--', 'Color', [0.92 0.45 0.0], 'LineWidth', 1.8, 'DisplayName', 'Raw Wheel Odometry');
        viz.tr_ekf2  = plot(viz.ax_map, NaN, NaN, '-', 'Color', [0.08 0.68 0.30], 'LineWidth', 2.0, 'DisplayName', '5-State 2D EKF Fusion');
        viz.dot_true = plot(viz.ax_map, NaN, NaN, 'bo', 'MarkerFaceColor', [0.16 0.44 0.84], 'MarkerSize', 7, 'HandleVisibility', 'off');

        xlim(viz.ax_map, [-0.2, 10.3]);
        if P.task_id == 1
            ylim(viz.ax_map, [-0.30, 0.30]);
        else
            ylim(viz.ax_map, [-0.52, 0.52]);
        end
        xlabel(viz.ax_map, 'Full 10 m Track X [m]');
        ylabel(viz.ax_map, 'Lateral Y [m]');
        title(viz.ax_map, 'Full 10 m Track Overview (Stretched Y-Scale to Inspect 40 cm Lane Margins)', 'FontSize', 10.5);
        legend(viz.ax_map, 'Location', 'northeast', 'NumColumns', 3, 'FontSize', 8.5);

        viz.hist_true = zeros(0, 2);
        viz.hist_odom = zeros(0, 2);
        viz.hist_ekf  = zeros(0, 2);
    end

    %% Append history
    viz.hist_true(end+1, :) = true_p(1:2)';
    viz.hist_odom(end+1, :) = odom_p(1:2)';
    viz.hist_ekf(end+1, :)  = ekf_p(1:2)';

    %% Update Car Polygons (exact URDF dimensions: 35.5 cm x 19.5 cm body, 6.8 cm x 2.7 cm tires)
    [bx, by] = box_poly(true_p(1), true_p(2), true_p(3), 0.355, 0.195);
    set(viz.chassis, 'XData', bx, 'YData', by);

    % Front directional windshield/camera marker shifted +0.10 m forward
    hx_c = true_p(1) + 0.10 * cos(true_p(3));
    hy_c = true_p(2) + 0.10 * sin(true_p(3));
    [hx, hy] = box_poly(hx_c, hy_c, true_p(3), 0.08, 0.13);
    set(viz.hood, 'XData', hx, 'YData', hy);

    % 4 wheels at URDF joint offsets: front x=+0.123, rear x=-0.130, y=+-0.118
    wheel_offsets = [ 0.123,  0.118;
                      0.123, -0.118;
                     -0.130,  0.118;
                     -0.130, -0.118];
    ct = cos(true_p(3)); st = sin(true_p(3));
    for w = 1:4
        wx_c = true_p(1) + ct * wheel_offsets(w,1) - st * wheel_offsets(w,2);
        wy_c = true_p(2) + st * wheel_offsets(w,1) + ct * wheel_offsets(w,2);
        [tx, ty] = box_poly(wx_c, wy_c, true_p(3), 0.068, 0.030);
        set(viz.tires(w), 'XData', tx, 'YData', ty);
    end

    % Ghost cars (Wheel Odometry = orange dashed, EKF = green solid)
    [ox, oy] = box_poly(odom_p(1), odom_p(2), odom_p(3), 0.355, 0.195);
    set(viz.odom_ghost, 'XData', ox, 'YData', oy);

    [ex, ey] = box_poly(ekf_p(1), ekf_p(2), ekf_p(3), 0.365, 0.205);
    set(viz.ekf_ghost, 'XData', ex, 'YData', ey);

    %% Update VL53L0X ToF Laser Cone
    sx = true_p(1) + P.tof_mount_x * ct;
    sy = true_p(2) + P.tof_mount_x * st;
    beam_len = min(tof_r, P.tof_max_range);
    ang_span = linspace(-P.tof_half_fov, P.tof_half_fov, 12);
    cone_x = [sx, sx + beam_len * cos(true_p(3) + ang_span), sx];
    cone_y = [sy, sy + beam_len * sin(true_p(3) + ang_span), sy];
    set(viz.tof_patch, 'XData', cone_x, 'YData', cone_y);
    if isfinite(tof_r) && tof_r < P.trigger_distance
        set(viz.tof_patch, 'FaceColor', [0.95 0.15 0.25], 'EdgeColor', [0.85 0.05 0.15], 'FaceAlpha', 0.38);
    else
        set(viz.tof_patch, 'FaceColor', [0.10 0.80 0.95], 'EdgeColor', [0.05 0.55 0.80], 'FaceAlpha', 0.20);
    end

    %% Update Trails & Follow-Cam Window
    set(viz.tr_true1, 'XData', viz.hist_true(:,1), 'YData', viz.hist_true(:,2));
    set(viz.tr_odom1, 'XData', viz.hist_odom(:,1), 'YData', viz.hist_odom(:,2));
    set(viz.tr_ekf1,  'XData', viz.hist_ekf(:,1),  'YData', viz.hist_ekf(:,2));

    set(viz.tr_true2, 'XData', viz.hist_true(:,1), 'YData', viz.hist_true(:,2));
    set(viz.tr_odom2, 'XData', viz.hist_odom(:,1), 'YData', viz.hist_odom(:,2));
    set(viz.tr_ekf2,  'XData', viz.hist_ekf(:,1),  'YData', viz.hist_ekf(:,2));
    set(viz.dot_true, 'XData', true_p(1), 'YData', true_p(2));

    cam_xmin = max(-0.4, true_p(1) - 1.1);
    cam_xmax = cam_xmin + 3.4;
    if P.task_id == 1
        ylim(viz.ax_cam, [-0.52, 0.52]);
    else
        ylim(viz.ax_cam, [-0.62, 0.62]);
    end
    xlim(viz.ax_cam, [cam_xmin, cam_xmax]);

    %% Update Live HUD Title
    err_odom_cm = 100.0 * hypot(odom_p(1) - true_p(1), odom_p(2) - true_p(2));
    err_ekf_cm  = 100.0 * hypot(ekf_p(1)  - true_p(1), ekf_p(2)  - true_p(2));
    if isfinite(tof_r) && tof_r < 9.9
        tof_str = sprintf('%.2f m', tof_r);
    else
        tof_str = 'CLEAR (>2m)';
    end
    set(viz.hud_title, 'String', sprintf( ...
        'Task %d [%s] | t = %.1f s | X = %.2f m, Y = %+.2f m, \\theta = %+.1f^\\circ | ToF: %s | Wheel Err: %.1f cm vs. EKF Err: %.1f cm', ...
        P.task_id, status_txt, t, true_p(1), true_p(2), rad2deg(true_p(3)), tof_str, err_odom_cm, err_ekf_cm));
end

function draw_road_and_obstacles(ax, P)
    if P.task_id == 1
        % Grey asphalt road + black electrical tape boundaries at +-0.20 m
        patch(ax, [-0.3 10.3 10.3 -0.3], [-0.26 -0.26 0.26 0.26], [0.86 0.88 0.89], ...
            'EdgeColor', 'none', 'HandleVisibility', 'off');
        plot(ax, [0 10], [ 0.20  0.20], 'k-', 'LineWidth', 3.0, 'HandleVisibility', 'off');
        plot(ax, [0 10], [-0.20 -0.20], 'k-', 'LineWidth', 3.0, 'HandleVisibility', 'off');
        plot(ax, [0 10], [ 0.00  0.00], ':', 'Color', [0.45 0.45 0.45], 'LineWidth', 1.0, 'HandleVisibility', 'off');
    else
        % Two-lane road: tape at -0.40, 0.00, +0.40 m
        patch(ax, [-0.3 10.3 10.3 -0.3], [-0.46 -0.46 0.46 0.46], [0.86 0.88 0.89], ...
            'EdgeColor', 'none', 'HandleVisibility', 'off');
        plot(ax, [0 10], [ 0.40  0.40], 'k-', 'LineWidth', 3.0, 'HandleVisibility', 'off');
        plot(ax, [0 10], [-0.40 -0.40], 'k-', 'LineWidth', 3.0, 'HandleVisibility', 'off');
        plot(ax, [0 10], [ 0.00  0.00], 'k--', 'LineWidth', 2.0, 'HandleVisibility', 'off');
        plot(ax, [0 10], [-0.20 -0.20], ':', 'Color', [0.48 0.48 0.48], 'LineWidth', 1.0, 'HandleVisibility', 'off');
        plot(ax, [0 10], [ 0.20  0.20], ':', 'Color', [0.48 0.48 0.48], 'LineWidth', 1.0, 'HandleVisibility', 'off');

        % Start & Finish lines
        plot(ax, [0.30 0.30], [-0.40 0.40], 'g-', 'LineWidth', 2.0, 'HandleVisibility', 'off');
        plot(ax, [10.0 10.0], [-0.40 0.40], 'b-', 'LineWidth', 2.5, 'HandleVisibility', 'off');

        % Cardboard box obstacles
        for i = 1:size(P.obstacles, 1)
            ox = P.obstacles(i,1); oy = P.obstacles(i,2); hw = P.obstacles(i,3);
            patch(ax, [ox-hw ox+hw ox+hw ox-hw], [oy-hw oy-hw oy+hw oy+hw], [0.82 0.22 0.18], ...
                'EdgeColor', [0.25 0.05 0.05], 'LineWidth', 1.5, 'HandleVisibility', 'off');
        end
    end
end

function [px, py] = box_poly(cx, cy, yaw, L, W)
    hx = 0.5 * L; hy = 0.5 * W;
    local_pts = [-hx, -hy;
                  hx, -hy;
                  hx,  hy;
                 -hx,  hy];
    R = [cos(yaw), -sin(yaw); sin(yaw), cos(yaw)];
    world_pts = (R * local_pts')';
    px = world_pts(:,1) + cx;
    py = world_pts(:,2) + cy;
end

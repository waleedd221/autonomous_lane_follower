function [ctrl, cmd_v, cmd_omega, y_ref, yaw_ref] = mission_stanley_step(ctrl, ekf, tof_range, P)
%MISSION_STANLEY_STEP Obstacle-triggered lane-switch executive + Stanley controller.
%   Operates in world/track coordinates by anchoring EKF relative odom pose to P.init_pose.

    % Convert relative odom EKF estimate to track coordinates
    c0 = cos(P.init_pose(3));
    s0 = sin(P.init_pose(3));
    x_est   = P.init_pose(1) + c0 * ekf.x(1) - s0 * ekf.x(2);
    y_est   = P.init_pose(2) + s0 * ekf.x(1) + c0 * ekf.x(2);
    yaw_est = wrap_to_pi(P.init_pose(3) + ekf.x(3));
    v_est   = max(0.0, ekf.x(4));

    % Stop cleanly at the 10 m finish line
    if x_est >= P.finish_x || ctrl.finished
        ctrl.finished = true;
        cmd_v = 0.0;
        cmd_omega = 0.0;
        y_ref = ctrl.target_y;
        yaw_ref = 0.0;
        return;
    end

    %% ToF Obstacle Detection & Lane-Switching State Machine (Task 2)
    if P.task_id == 2 && ~ctrl.switching
        % Confirm obstacle with hysteresis / consecutive hits
        if isfinite(tof_range) && tof_range < P.trigger_distance
            ctrl.confirm_count = ctrl.confirm_count + 1;
        else
            ctrl.confirm_count = 0;
        end

        if ctrl.confirm_count >= 3 && (x_est - ctrl.last_switch_end_x) > 1.0
            ctrl.switching = true;
            ctrl.switch_start_x = x_est;
            ctrl.from_y = ctrl.target_y;
            if ctrl.current_lane == 0
                ctrl.current_lane = 1;
                ctrl.target_y = P.left_lane_y;
            else
                ctrl.current_lane = 0;
                ctrl.target_y = P.right_lane_y;
            end
            ctrl.switches_triggered = ctrl.switches_triggered + 1;
            ctrl.confirm_count = 0;
        end
    end

    %% Smooth Cosine S-Curve Reference Trajectory Generation
    if ctrl.switching
        u = (x_est - ctrl.switch_start_x) / P.lane_switch_len;
        if u >= 1.0
            ctrl.switching = false;
            ctrl.last_switch_end_x = x_est;
            y_ref = ctrl.target_y;
            yaw_ref = 0.0;
        else
            u = max(0.0, u);
            dy = ctrl.target_y - ctrl.from_y;
            y_ref = ctrl.from_y + 0.5 * dy * (1.0 - cos(pi * u));
            dydx  = (0.5 * dy * pi / P.lane_switch_len) * sin(pi * u);
            yaw_ref = atan(dydx);
        end
    else
        y_ref = ctrl.target_y;
        yaw_ref = 0.0;
    end

    %% Stanley Lateral & Heading Control Law (Plan.pdf Section 3.4)
    e_lat = y_ref - y_est;
    e_psi = wrap_to_pi(yaw_ref - yaw_est);

    delta_stanley = P.k_heading * e_psi + atan((P.k_stanley * e_lat) / (v_est + P.stanley_eps));

    cmd_v = P.cruise_speed;
    cmd_omega = min(max(delta_stanley, -P.omega_max), P.omega_max);
end

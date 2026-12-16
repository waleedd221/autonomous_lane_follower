function res = simulate_task(task_id, seed)
%SIMULATE_TASK Run full closed-loop autonomous simulation for Task 1 or Task 2.

    if nargin < 2
        seed = 42;
    end
    rng(seed);

    P = robot_params(task_id);
    N = round(P.max_time / P.dt);

    % True vehicle state: [x; y; theta; v; omega_wheel] in track frame
    true_state = [P.init_pose; 0.0; 0.0];

    % Raw 4WD wheel odometry (relative odom frame -> anchored to init_pose for comparison)
    odom.x = 0.0;
    odom.y = 0.0;
    odom.yaw = 0.0;
    odom.vx = 0.0;
    odom.wz = 0.0;
    odom.distance = 0.0;

    % Custom 5-state 2D EKF (relative odom frame)
    ekf.x = zeros(5, 1);
    ekf.P = diag([1e-3, 1e-3, 1e-3, 0.05, 0.05]);
    ekf.distance = 0.0;

    % Mission Executive & Stanley controller state
    ctrl.current_lane = 0;       % 0 = Right lane, 1 = Left lane
    ctrl.target_y = P.right_lane_y;
    ctrl.from_y = P.right_lane_y;
    ctrl.switching = false;
    ctrl.switch_start_x = 0.0;
    ctrl.last_switch_end_x = -10.0;
    ctrl.confirm_count = 0;
    ctrl.switches_triggered = 0;
    ctrl.finished = false;

    % Preallocate logs
    t_log      = zeros(N, 1);
    true_pose  = zeros(N, 3);
    odom_pose  = zeros(N, 3);
    ekf_pose   = zeros(N, 3);
    ekf_vel    = zeros(N, 2);
    cmd_log    = zeros(N, 2);
    ref_log    = zeros(N, 2);
    tof_log    = inf(N, 1);
    P_trace    = zeros(N, 3);

    c0 = cos(P.init_pose(3));
    s0 = sin(P.init_pose(3));
    k_end = N;

    for k = 1:N
        t = (k - 1) * P.dt;

        % 1. Sensors read current physical state
        meas = sensor_suite_step(true_state, 0.0, 0.0, ctrl.target_y, P);

        % 2. Mission Executive & Stanley Controller compute /cmd_vel from EKF + ToF
        [ctrl, cmd_v, cmd_omega, y_ref, yaw_ref] = mission_stanley_step(ctrl, ekf, meas.tof_range, P);

        % 3. Physical 4WD Skid-Steer Vehicle Plant advances one time step dt
        [true_state, dphi_L_true, dphi_R_true] = vehicle_plant_step(true_state, cmd_v, cmd_omega, P);

        % 4. Sample noisy wheel encoders & MPU6050 IMU after motion increment
        meas = sensor_suite_step(true_state, dphi_L_true, dphi_R_true, ctrl.target_y, P);

        % 5. Raw Wheel Odometry integration
        odom = wheel_odometry_step(odom, meas.dphi_L, meas.dphi_R, P);

        % 6. 5-State 2D EKF Sensor Fusion (Wheel Odometry + IMU with bias removal)
        imu_wz_corr = meas.imu_wz - P.imu_gyro_bias;
        ekf = ekf_localization_step(ekf, odom.vx, odom.wz, meas.imu_yaw, imu_wz_corr, P);

        % Transform odom-frame estimates into world track coordinates for plotting & RMSE
        wx = P.init_pose(1) + c0 * odom.x - s0 * odom.y;
        wy = P.init_pose(2) + s0 * odom.x + c0 * odom.y;
        wyaw = wrap_to_pi(P.init_pose(3) + odom.yaw);

        ex = P.init_pose(1) + c0 * ekf.x(1) - s0 * ekf.x(2);
        ey = P.init_pose(2) + s0 * ekf.x(1) + c0 * ekf.x(2);
        eyaw = wrap_to_pi(P.init_pose(3) + ekf.x(3));

        t_log(k)        = t;
        true_pose(k, :) = true_state(1:3)';
        odom_pose(k, :) = [wx, wy, wyaw];
        ekf_pose(k, :)  = [ex, ey, eyaw];
        ekf_vel(k, :)   = [ekf.x(4), ekf.x(5)];
        cmd_log(k, :)   = [cmd_v, cmd_omega];
        ref_log(k, :)   = [y_ref, yaw_ref];
        tof_log(k)      = meas.tof_range;
        P_trace(k, :)   = [ekf.P(1,1), ekf.P(2,2), ekf.P(3,3)];

        if ctrl.finished && abs(true_state(4)) < 0.005
            k_end = k;
            break;
        end
    end

    % Trim logs
    res.P = P;
    res.t = t_log(1:k_end);
    res.true_pose = true_pose(1:k_end, :);
    res.odom_pose = odom_pose(1:k_end, :);
    res.ekf_pose  = ekf_pose(1:k_end, :);
    res.ekf_vel   = ekf_vel(1:k_end, :);
    res.cmd       = cmd_log(1:k_end, :);
    res.ref       = ref_log(1:k_end, :);
    res.tof       = tof_log(1:k_end);
    res.P_diag    = P_trace(1:k_end, :);

    % Compute accuracy & safety metrics
    res.odom_err_cm = 100.0 * hypot(res.odom_pose(:,1) - res.true_pose(:,1), ...
                                    res.odom_pose(:,2) - res.true_pose(:,2));
    res.ekf_err_cm  = 100.0 * hypot(res.ekf_pose(:,1)  - res.true_pose(:,1), ...
                                    res.ekf_pose(:,2)  - res.true_pose(:,2));

    res.odom_pos_rmse_cm = sqrt(mean(res.odom_err_cm.^2));
    res.ekf_pos_rmse_cm  = sqrt(mean(res.ekf_err_cm.^2));
    res.odom_max_err_cm  = max(res.odom_err_cm);
    res.ekf_max_err_cm   = max(res.ekf_err_cm);

    odom_dyaw = wrap_to_pi(res.odom_pose(:,3) - res.true_pose(:,3));
    ekf_dyaw  = wrap_to_pi(res.ekf_pose(:,3)  - res.true_pose(:,3));
    res.odom_yaw_rmse_deg = rad2deg(sqrt(mean(odom_dyaw.^2)));
    res.ekf_yaw_rmse_deg  = rad2deg(sqrt(mean(ekf_dyaw.^2)));

    res.completion_time_s = res.t(end);
    res.switches_triggered = ctrl.switches_triggered;

    % Check minimum obstacle clearance (Task 2) and outer boundary clearance
    half_w = 0.5 * P.robot_width;
    if task_id == 1
        res.outer_tape_violated = any(abs(res.true_pose(:,2)) + half_w > 0.20);
        res.min_obs_clearance_cm = inf;
    else
        res.outer_tape_violated = any(abs(res.true_pose(:,2)) + half_w > 0.40);
        min_clr = inf;
        for i = 1:size(P.obstacles, 1)
            d = hypot(res.true_pose(:,1) - P.obstacles(i,1), res.true_pose(:,2) - P.obstacles(i,2)) ...
                - (P.obstacles(i,3) + half_w);
            min_clr = min(min_clr, min(d));
        end
        res.min_obs_clearance_cm = 100.0 * min_clr;
    end
end

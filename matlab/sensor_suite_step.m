function meas = sensor_suite_step(true_state, dphi_L_true, dphi_R_true, active_lane_y, P)
%SENSOR_SUITE_STEP Simulates wheel encoders, MPU6050 IMU, VL53L0X ToF, and camera BEV.

    x = true_state(1);
    y = true_state(2);
    theta = true_state(3);
    w_chassis = P.skid_yaw_efficiency * true_state(5);

    % 1. Quadrature wheel encoders (quantized ticks + Gaussian jitter)
    tick_rad = (2.0 * pi) / P.enc_ticks_per_rev;
    dphi_L_noisy = dphi_L_true + P.enc_angle_noise * sqrt(P.dt) * randn();
    dphi_R_noisy = dphi_R_true + P.enc_angle_noise * sqrt(P.dt) * randn();
    meas.dphi_L = round(dphi_L_noisy / tick_rad) * tick_rad;
    meas.dphi_R = round(dphi_R_noisy / tick_rad) * tick_rad;

    % 2. MPU6050 IMU (chassis yaw rate + relative DMP orientation yaw)
    meas.imu_wz  = w_chassis + P.imu_gyro_bias + P.imu_gyro_std * randn();
    meas.imu_yaw = wrap_to_pi(theta - P.init_pose(3) + P.imu_yaw_std * randn());

    % 3. VL53L0X ToF forward obstacle range sensor
    sx = x + P.tof_mount_x * cos(theta);
    sy = y + P.tof_mount_x * sin(theta);
    min_range = inf;

    for i = 1:size(P.obstacles, 1)
        ox = P.obstacles(i, 1);
        oy = P.obstacles(i, 2);
        hw = P.obstacles(i, 3);
        dx = ox - hw - sx;
        dy = oy - sy;
        dist = hypot(dx, dy);
        bearing = wrap_to_pi(atan2(dy, dx) - theta);
        % Check if obstacle front face lies within sensor cone & range
        if dx > 0.02 && dist <= P.tof_max_range && ...
           (abs(bearing) <= P.tof_half_fov || abs(dy) <= hw + 0.04)
            noisy_r = max(0.04, dist + P.tof_noise_std * randn());
            if noisy_r < min_range
                min_range = noisy_r;
            end
        end
    end
    meas.tof_range = min_range;

    % 4. Camera Bird's-Eye View (BEV) lane offset & heading error
    meas.cam_lat_err = (active_lane_y - y) + P.cam_lat_std * randn();
    meas.cam_hdg_err = wrap_to_pi(0.0 - theta) + P.cam_hdg_std * randn();
end

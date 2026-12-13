function ekf = ekf_localization_step(ekf, v_wheel, w_wheel, imu_yaw, imu_wz, P)
%EKF_LOCALIZATION_STEP 5-State Planar Extended Kalman Filter (Wheel + IMU Fusion).
%   Exact MATLAB counterpart of auto_robot_localization/ekf_core.py.
%   State vector: ekf.x = [px; py; theta; v; omega]
%   Covariance  : ekf.P (5x5 symmetric positive-definite matrix)

    dt = P.dt;
    px    = ekf.x(1);
    py    = ekf.x(2);
    theta = ekf.x(3);
    v     = ekf.x(4);
    omega = ekf.x(5);

    %% 1. EKF Time Update (Prediction) with RK2 Midpoint Motion Model
    alpha = theta + 0.5 * omega * dt;
    ca = cos(alpha);
    sa = sin(alpha);

    dx = v * dt * ca;
    dy = v * dt * sa;

    ekf.x(1) = px + dx;
    ekf.x(2) = py + dy;
    ekf.x(3) = wrap_to_pi(theta + omega * dt);
    ekf.distance = ekf.distance + hypot(dx, dy);

    % Analytical Jacobian F_k = df / dx (5x5)
    F = eye(5);
    F(1, 3) = -v * dt * sa;
    F(1, 4) =  dt * ca;
    F(1, 5) = -0.5 * v * (dt^2) * sa;
    F(2, 3) =  v * dt * ca;
    F(2, 4) =  dt * sa;
    F(2, 5) =  0.5 * v * (dt^2) * ca;
    F(3, 5) =  dt;

    % Process noise covariance Q(dt)
    q_pos = (0.5 * P.ekf_sigma_a * dt^2)^2 + 1e-7;
    q_yaw = (0.5 * P.ekf_sigma_alpha * dt^2)^2 + 1e-7;
    q_vel = (P.ekf_sigma_a * dt)^2 + 1e-5;
    q_omg = (P.ekf_sigma_alpha * dt)^2 + 1e-5;
    Q = diag([q_pos, q_pos, q_yaw, q_vel, q_omg]);

    ekf.P = F * ekf.P * F' + Q;

    %% 2. Measurement Update A: Wheel Odometry Twist [v_wheel; w_wheel]
    H_w = [0, 0, 0, 1, 0;
           0, 0, 0, 0, 1];
    z_w = [v_wheel; w_wheel];
    inn_w = z_w - H_w * ekf.x;
    ekf = joseph_update(ekf, H_w, inn_w, P.ekf_R_wheel);

    %% 3. Measurement Update B: Conditioned MPU6050 IMU [imu_yaw; imu_wz]
    H_i = [0, 0, 1, 0, 0;
           0, 0, 0, 0, 1];
    inn_yaw = wrap_to_pi(imu_yaw - ekf.x(3));
    inn_wz  = imu_wz - ekf.x(5);
    inn_i   = [inn_yaw; inn_wz];
    ekf = joseph_update(ekf, H_i, inn_i, P.ekf_R_imu);
end

function ekf = joseph_update(ekf, H, innovation, R)
    S = H * ekf.P * H' + R;
    K = (ekf.P * H') / S;
    ekf.x = ekf.x + K * innovation;
    ekf.x(3) = wrap_to_pi(ekf.x(3));
    I_KH = eye(5) - K * H;
    ekf.P = I_KH * ekf.P * I_KH' + K * R * K';
end

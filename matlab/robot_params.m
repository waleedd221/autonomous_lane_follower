function P = robot_params(task_id)
%ROBOT_PARAMS Physical, sensor, EKF, and controller parameters for auto_robot.
%   Matches auto_robot.urdf, Plan.pdf, and MCT443s Course Project v1.0.
%   task_id: 1 (Single 10m lane) or 2 (Two-lane 10m obstacle avoidance)

    if nargin < 1
        task_id = 2;
    end

    %% Simulation timing
    P.dt = 0.02;                 % 50 Hz discrete simulation step [s]
    P.max_time = 42.0;           % Maximum simulation duration [s]
    P.task_id = task_id;

    %% Vehicle mechanical geometry (from auto_robot.urdf)
    P.wheel_radius = 0.034;      % Wheel radius r [m]
    P.track_width  = 0.2697;     % Left-to-right wheel separation L [m]
    P.wheelbase    = 0.2524;     % Front-to-rear axle distance [m]
    P.robot_width  = 0.270;      % Outer tire-to-tire width [m] (fits 40 cm lane)
    P.v_max        = 0.35;       % Max linear speed [m/s]
    P.omega_max    = 1.00;       % Max yaw rate [rad/s]
    P.motor_tau    = 0.06;       % Closed-loop wheel velocity time constant [s]

    % 4WD Skid-Steer lateral tire slip factor during turns:
    % Rectangular 4-wheel contact patch scrubs sideways, reducing actual chassis
    % yaw rate relative to ideal 2-wheel kinematics (~0.767 measured in Gazebo).
    P.skid_yaw_efficiency = 0.765;

    %% Track & obstacle geometry (Section 4.1 & 4.2 of MCT443s spec)
    P.track_length = 10.0;       % 10 m straight road
    P.finish_x     = 9.60;       % Stop front bumper cleanly at 10 m finish line
    P.lane_width   = 0.40;       % 40 cm lane width

    if task_id == 1
        % Task 1: Single 40 cm lane centered at y = 0.0 m
        % Small realistic initial placement offset (2.5 cm, -3 deg) to test convergence
        P.init_pose = [0.30; 0.025; deg2rad(-3.0)];
        P.right_lane_y = 0.00;
        P.left_lane_y  = 0.00;
        P.obstacles = zeros(0, 3);  % [x, y, half_width]
    else
        % Task 2: Two 40 cm lanes: Right lane y = -0.20 m, Left lane y = +0.20 m
        % Obstacles at 4 m (Right lane) and 8 m (Left lane)
        P.init_pose = [0.30; -0.20; 0.0];
        P.right_lane_y = -0.20;
        P.left_lane_y  =  0.20;
        P.obstacles = [
            4.00, -0.20, 0.075;   % Obstacle 1: Right lane at 4.0 m (15 cm box)
            8.00,  0.20, 0.075    % Obstacle 2: Left lane at 8.0 m (15 cm box)
        ];
    end

    %% Sensor parameters (Wheel Encoders, MPU6050 IMU, VL53L0X ToF, Camera BEV)
    P.enc_ticks_per_rev = 720;               % Quadrature encoder resolution
    P.enc_angle_noise   = 0.004;             % Wheel angle noise std [rad]
    P.imu_gyro_bias     = 0.003;             % Residual gyro bias after tare [rad/s]
    P.imu_gyro_std      = 0.015;             % MPU6050 gyro noise std [rad/s]
    P.imu_yaw_std       = 0.020;             % MPU6050 DMP yaw noise std [rad]
    P.cam_lat_std       = 0.004;             % Camera BEV lateral offset std [m]
    P.cam_hdg_std       = 0.010;             % Camera BEV heading error std [rad]
    P.tof_mount_x       = 0.217;             % ToF sensor offset ahead of base_link [m]
    P.tof_max_range     = 2.00;              % VL53L0X max range [m]
    P.tof_half_fov      = 0.20;              % Horizontal half-cone angle [rad]
    P.tof_noise_std     = 0.008;             % ToF range noise std [m]

    %% EKF State Estimation parameters (matches auto_robot_localization/ekf_core.py)
    P.ekf_sigma_a       = 0.80;              % Linear accel process std [m/s^2]
    P.ekf_sigma_alpha   = 2.00;              % Angular accel process std [rad/s^2]
    P.ekf_R_wheel       = diag([0.0025, 0.0900]); % High trust in v, low trust in wheel wz
    P.ekf_R_imu         = diag([0.0025, 0.0004]); % High trust in IMU yaw & gyro wz

    %% Mission Executive & Stanley Controller parameters (Plan.pdf Section 3)
    P.cruise_speed      = 0.30;              % Target forward speed [m/s]
    P.trigger_distance  = 1.45;              % ToF obstacle trigger threshold [m]
    P.lane_switch_len   = 1.45;              % Longitudinal S-curve transition length [m]
    P.k_stanley         = 1.35;              % Stanley cross-track gain k
    P.k_heading         = 2.20;              % Heading alignment gain
    P.stanley_eps       = 0.05;              % Softening constant epsilon [m/s]
end

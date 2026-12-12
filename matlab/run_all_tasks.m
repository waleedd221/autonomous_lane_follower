%RUN_ALL_TASKS Master MATLAB simulation script for MCT443s Bonus (Section 5.7).
%   Simulates Task 1 (10 m Lane Following) and Task 2 (10 m Obstacle Avoidance
%   with Lane Switching), evaluates Raw 4WD Wheel Odometry vs. 5-State 2D EKF
%   Sensor Fusion, and saves high-resolution figures into matlab/figures/.

clear; clc; close all;
this_dir = fileparts(mfilename('fullpath'));
addpath(this_dir);
fig_dir = fullfile(this_dir, 'figures');
if ~exist(fig_dir, 'dir')
    mkdir(fig_dir);
end

fprintf('======================================================================\n');
fprintf(' MCT443s Autonomous Mobile Robot - MATLAB Simulation & EKF Benchmark\n');
fprintf('======================================================================\n\n');

%% 1. Run Task 1 (Single-Lane 10 m Road) & Task 2 (Two-Lane Obstacle Avoidance)
r1 = simulate_task(1, 42);
r2 = simulate_task(2, 42);

fprintf('--- TASK 1: 10 m Single-Lane Following (40 cm width) ---\n');
fprintf('  Completion Time      : %.2f s (Final X = %.2f m)\n', r1.completion_time_s, r1.true_pose(end,1));
fprintf('  Outer Tape Touched?  : %s\n', string(r1.outer_tape_violated));
fprintf('  Wheel Odometry RMSE  : Pos = %.2f cm (Max = %.2f cm) | Yaw = %.2f deg\n', ...
    r1.odom_pos_rmse_cm, r1.odom_max_err_cm, r1.odom_yaw_rmse_deg);
fprintf('  5-State 2D EKF RMSE  : Pos = %.2f cm (Max = %.2f cm) | Yaw = %.2f deg\n\n', ...
    r1.ekf_pos_rmse_cm, r1.ekf_max_err_cm, r1.ekf_yaw_rmse_deg);

fprintf('--- TASK 2: 10 m Two-Lane Obstacle Avoidance (4 m Right, 8 m Left) ---\n');
fprintf('  Completion Time      : %.2f s (Final X = %.2f m)\n', r2.completion_time_s, r2.true_pose(end,1));
fprintf('  ToF Lane Switches    : %d triggered automatically\n', r2.switches_triggered);
fprintf('  Outer Tape Touched?  : %s | Min Obstacle Clearance = %.1f cm\n', ...
    string(r2.outer_tape_violated), r2.min_obs_clearance_cm);
fprintf('  Wheel Odometry RMSE  : Pos = %.2f cm (Max = %.2f cm) | Yaw = %.2f deg\n', ...
    r2.odom_pos_rmse_cm, r2.odom_max_err_cm, r2.odom_yaw_rmse_deg);
fprintf('  5-State 2D EKF RMSE  : Pos = %.2f cm (Max = %.2f cm) | Yaw = %.2f deg\n\n', ...
    r2.ekf_pos_rmse_cm, r2.ekf_max_err_cm, r2.ekf_yaw_rmse_deg);

%% 2. Plot Figure 1: Task 1 Single-Lane Following & EKF Convergence
f1 = figure('Visible', 'off', 'Position', [100, 100, 1050, 780], 'Color', 'w');
tiledlayout(3, 1, 'TileSpacing', 'compact', 'Padding', 'compact');

nexttile; hold on; grid on;
yline( 0.20, 'k-', 'LineWidth', 2.0, 'DisplayName', 'Black Tape Boundaries (\pm0.20 m)');
yline(-0.20, 'k-', 'LineWidth', 2.0, 'HandleVisibility', 'off');
yline( 0.00, '--', 'Color', [0.5 0.5 0.5], 'LineWidth', 1.1, 'DisplayName', 'Lane Center (y = 0.00 m)');
fill([r1.true_pose(:,1); flipud(r1.true_pose(:,1))], ...
     [r1.true_pose(:,2) + 0.5*r1.P.robot_width; flipud(r1.true_pose(:,2) - 0.5*r1.P.robot_width)], ...
     [0.80 0.90 1.00], 'FaceAlpha', 0.45, 'EdgeColor', 'none', 'DisplayName', 'Robot Tire Envelope (27 cm width)');
plot(r1.true_pose(:,1), r1.true_pose(:,2), 'k-', 'LineWidth', 2.0, 'DisplayName', 'True Vehicle Path');
plot(r1.odom_pose(:,1), r1.odom_pose(:,2), '--', 'Color', [0.88 0.45 0.0], 'LineWidth', 1.7, ...
    'DisplayName', sprintf('Raw Wheel Odometry (RMSE = %.2f cm)', r1.odom_pos_rmse_cm));
plot(r1.ekf_pose(:,1), r1.ekf_pose(:,2), '-', 'Color', [0.12 0.60 0.32], 'LineWidth', 1.9, ...
    'DisplayName', sprintf('5-State 2D EKF (RMSE = %.2f cm)', r1.ekf_pos_rmse_cm));
ylim([-0.26, 0.26]); xlim([0, 10]);
xlabel('Track X [m]'); ylabel('Lateral Y [m]');
title('Task 1 (10 m Single Lane): Stanley Centerline Convergence & Localization Accuracy');
legend('Location', 'northeast', 'NumColumns', 2, 'FontSize', 8.5);

nexttile; hold on; grid on;
plot(r1.t, rad2deg(r1.true_pose(:,3)), 'k-', 'LineWidth', 2.0, 'DisplayName', 'True Heading');
plot(r1.t, rad2deg(r1.odom_pose(:,3)), '--', 'Color', [0.88 0.45 0.0], 'LineWidth', 1.6, ...
    'DisplayName', sprintf('Wheel Odom Heading (RMSE = %.2f^\\circ)', r1.odom_yaw_rmse_deg));
plot(r1.t, rad2deg(r1.ekf_pose(:,3)), '-', 'Color', [0.12 0.60 0.32], 'LineWidth', 1.8, ...
    'DisplayName', sprintf('2D EKF Heading (RMSE = %.2f^\\circ)', r1.ekf_yaw_rmse_deg));
xlabel('Time [s]'); ylabel('Heading \theta [deg]');
title('Task 1 Heading Stabilization from Initial -3^\circ Offset');
legend('Location', 'southeast', 'FontSize', 8.5);

nexttile; hold on; grid on;
plot(r1.t, r1.odom_err_cm, '--', 'Color', [0.88 0.45 0.0], 'LineWidth', 1.7, 'DisplayName', 'Raw Wheel Odometry Error [cm]');
plot(r1.t, r1.ekf_err_cm, '-', 'Color', [0.12 0.60 0.32], 'LineWidth', 1.9, 'DisplayName', '5-State 2D EKF Error [cm]');
xlabel('Time [s]'); ylabel('2D Position Error [cm]');
title('Task 1 Localization Error Over 10 m Straight Track');
legend('Location', 'northwest', 'FontSize', 8.5);

exportgraphics(f1, fullfile(fig_dir, 'matlab_task1_lane_following.png'), 'Resolution', 180);

%% 3. Plot Figure 2: Task 2 Two-Lane Obstacle Avoidance & EKF Sensor Fusion
f2 = figure('Visible', 'off', 'Position', [100, 100, 1080, 960], 'Color', 'w');
tiledlayout(4, 1, 'TileSpacing', 'compact', 'Padding', 'compact');

nexttile; hold on; grid on;
yline( 0.40, 'k-', 'LineWidth', 2.2, 'DisplayName', 'Outer Black Tape (\pm0.40 m)');
yline(-0.40, 'k-', 'LineWidth', 2.2, 'HandleVisibility', 'off');
yline( 0.00, 'k--', 'LineWidth', 1.4, 'DisplayName', 'Center Divider Tape (0.00 m)');
yline(-0.20, ':', 'Color', [0.55 0.55 0.55], 'LineWidth', 1.0, 'DisplayName', 'Lane Centers (\pm0.20 m)');
yline( 0.20, ':', 'Color', [0.55 0.55 0.55], 'LineWidth', 1.0, 'HandleVisibility', 'off');

% Draw obstacles as 15 cm x 15 cm boxes
rectangle('Position', [4.0 - 0.075, -0.20 - 0.075, 0.15, 0.15], ...
    'FaceColor', [0.85 0.20 0.20], 'EdgeColor', 'k', 'LineWidth', 1.2);
rectangle('Position', [8.0 - 0.075,  0.20 - 0.075, 0.15, 0.15], ...
    'FaceColor', [0.85 0.20 0.20], 'EdgeColor', 'k', 'LineWidth', 1.2);
scatter([4.0, 8.0], [-0.20, 0.20], 70, [0.85 0.20 0.20], 's', 'filled', 'DisplayName', 'Obstacles (4 m Right, 8 m Left)');

fill([r2.true_pose(:,1); flipud(r2.true_pose(:,1))], ...
     [r2.true_pose(:,2) + 0.5*r2.P.robot_width; flipud(r2.true_pose(:,2) - 0.5*r2.P.robot_width)], ...
     [0.80 0.90 1.00], 'FaceAlpha', 0.40, 'EdgeColor', 'none', 'DisplayName', 'Robot Tire Envelope (27 cm)');
plot(r2.true_pose(:,1), r2.true_pose(:,2), 'k-', 'LineWidth', 2.2, 'DisplayName', 'True 4WD Vehicle Path');
plot(r2.odom_pose(:,1), r2.odom_pose(:,2), '--', 'Color', [0.90 0.45 0.0], 'LineWidth', 1.9, ...
    'DisplayName', sprintf('Raw 4WD Wheel Odom (RMSE = %.2f cm, Max = %.1f cm)', r2.odom_pos_rmse_cm, r2.odom_max_err_cm));
plot(r2.ekf_pose(:,1), r2.ekf_pose(:,2), '-', 'Color', [0.10 0.60 0.32], 'LineWidth', 2.1, ...
    'DisplayName', sprintf('5-State 2D EKF Fusion (RMSE = %.2f cm, Max = %.1f cm)', r2.ekf_pos_rmse_cm, r2.ekf_max_err_cm));
ylim([-0.48, 0.48]); xlim([0, 10]);
xlabel('Track X [m]'); ylabel('Lateral Y [m]');
title('Task 2 (10 m Two-Lane Obstacle Avoidance): ToF-Triggered Lane Switching & EKF Fusion');
legend('Location', 'northeast', 'NumColumns', 2, 'FontSize', 8.0);

nexttile; hold on; grid on;
plot(r2.t, rad2deg(r2.true_pose(:,3)), 'k-', 'LineWidth', 2.1, 'DisplayName', 'True Chassis Heading');
plot(r2.t, rad2deg(r2.odom_pose(:,3)), '--', 'Color', [0.90 0.45 0.0], 'LineWidth', 1.8, ...
    'DisplayName', sprintf('Wheel Odometry Heading (RMSE = %.2f^\\circ)', r2.odom_yaw_rmse_deg));
plot(r2.t, rad2deg(r2.ekf_pose(:,3)), '-', 'Color', [0.10 0.60 0.32], 'LineWidth', 2.0, ...
    'DisplayName', sprintf('2D EKF Fused Heading (RMSE = %.2f^\\circ)', r2.ekf_yaw_rmse_deg));
xlabel('Time [s]'); ylabel('Heading \theta [deg]');
title('Heading Estimation During S-Curve Maneuvers (4WD Skid-Steer Slip vs. IMU Correction)');
legend('Location', 'northeast', 'FontSize', 8.5);

nexttile; hold on; grid on;
plot(r2.t, r2.odom_err_cm, '--', 'Color', [0.90 0.45 0.0], 'LineWidth', 1.9, 'DisplayName', 'Raw 4WD Wheel Odometry Error [cm]');
plot(r2.t, r2.ekf_err_cm, '-', 'Color', [0.10 0.60 0.32], 'LineWidth', 2.0, 'DisplayName', '5-State 2D EKF Sensor Fusion Error [cm]');
xlabel('Time [s]'); ylabel('Position Error [cm]');
title('Instantaneous 2D Position Error Comparison');
legend('Location', 'northwest', 'FontSize', 8.5);

nexttile; hold on; grid on;
tof_plot = r2.tof; tof_plot(~isfinite(tof_plot)) = NaN;
yyaxis left;
plot(r2.t, r2.cmd(:,2), '-', 'Color', [0.15 0.38 0.78], 'LineWidth', 1.8, 'DisplayName', 'Stanley Yaw Rate Cmd \omega_{cmd} [rad/s]');
ylabel('\omega_{cmd} [rad/s]'); ylim([-1.1, 1.1]);
yyaxis right;
plot(r2.t, tof_plot, 'm-', 'LineWidth', 2.0, 'DisplayName', 'VL53L0X ToF Range [m]');
yline(r2.P.trigger_distance, 'r:', 'LineWidth', 1.4, 'DisplayName', 'ToF Switch Trigger (1.45 m)');
ylabel('ToF Distance [m]'); ylim([0, 2.2]);
xlabel('Time [s]');
title('ToF Sensor Obstacle Detection & Closed-Loop Stanley Steering Commands');
legend('Location', 'northeast', 'FontSize', 8.5);

exportgraphics(f2, fullfile(fig_dir, 'matlab_task2_obstacle_avoidance_ekf.png'), 'Resolution', 180);
fprintf('Saved MATLAB figures to: %s\n', fig_dir);

%BUILD_SIMULINK_MODEL Programmatically builds, arranges, saves, and verifies
%   the closed-loop Simulink model 'auto_robot_simulink.slx' (MCT443s Sec. 5.7).

clear; clc; close all;
this_dir = fileparts(mfilename('fullpath'));
addpath(this_dir);
cd(this_dir);

fig_dir = fullfile(this_dir, 'figures');
if ~exist(fig_dir, 'dir')
    mkdir(fig_dir);
end

mdl = 'auto_robot_simulink';
if bdIsLoaded(mdl)
    close_system(mdl, 0);
end
slx_path = fullfile(this_dir, [mdl '.slx']);
if exist(slx_path, 'file')
    delete(slx_path);
end

load_system('simulink');
new_system(mdl);

% Configure fixed-step 50 Hz discrete solver (dt = 0.02 s, StopTime = 35.0 s)
set_param(mdl, ...
    'SolverType', 'Fixed-step', ...
    'Solver', 'FixedStepDiscrete', ...
    'FixedStep', '0.02', ...
    'StopTime', '35.0');

%% 1. Add the 5 Modular Autonomous Vehicle Subsystems (MATLAB System Blocks)
sys_blk = 'simulink/User-Defined Functions/MATLAB System';

add_block(sys_blk, [mdl '/Mission_and_Stanley_Controller'], ...
    'System', 'Sys_MissionStanley', ...
    'SimulateUsing', 'Interpreted execution', ...
    'BackgroundColor', 'lightBlue', ...
    'Position', [80, 120, 300, 240]);

add_block(sys_blk, [mdl '/Vehicle_4WD_SkidSteer_Plant'], ...
    'System', 'Sys_VehiclePlant4WD', ...
    'SimulateUsing', 'Interpreted execution', ...
    'BackgroundColor', 'orange', ...
    'Position', [380, 120, 600, 240]);

add_block(sys_blk, [mdl '/Sensors_Encoders_IMU_ToF'], ...
    'System', 'Sys_SensorSuite', ...
    'SimulateUsing', 'Interpreted execution', ...
    'BackgroundColor', 'yellow', ...
    'Position', [680, 120, 900, 240]);

add_block(sys_blk, [mdl '/Wheel_Odometry_RK2'], ...
    'System', 'Sys_WheelOdometry', ...
    'SimulateUsing', 'Interpreted execution', ...
    'BackgroundColor', '[0.96 0.87 0.70]', ...
    'Position', [980, 60, 1190, 155]);

add_block(sys_blk, [mdl '/EKF_5State_2D_Localization'], ...
    'System', 'Sys_EkfLocalization', ...
    'SimulateUsing', 'Interpreted execution', ...
    'BackgroundColor', 'green', ...
    'Position', [1270, 105, 1500, 245]);

%% 2. Add Feedback Unit Delays (breaks discrete closed-loop algebraic loop cleanly)
add_block('simulink/Discrete/Unit Delay', [mdl '/Delay_EKF_Pose'], ...
    'InitialCondition', '[0; 0; 0]', 'SampleTime', '0.02', ...
    'Orientation', 'left', 'Position', [700, 340, 745, 375]);

add_block('simulink/Discrete/Unit Delay', [mdl '/Delay_EKF_Speed'], ...
    'InitialCondition', '0', 'SampleTime', '0.02', ...
    'Orientation', 'left', 'Position', [700, 400, 745, 435]);

add_block('simulink/Discrete/Unit Delay', [mdl '/Delay_ToF_Range'], ...
    'InitialCondition', '10.0', 'SampleTime', '0.02', ...
    'Orientation', 'left', 'Position', [520, 460, 565, 495]);

%% 3. Add Scopes & Workspace Loggers for Inspection and Plotting
add_block('simulink/Sinks/Scope', [mdl '/Scope_Poses'], ...
    'NumInputPorts', '3', 'Position', [1600, 40, 1650, 120]);
add_block('simulink/Sinks/Scope', [mdl '/Scope_Control_and_ToF'], ...
    'NumInputPorts', '4', 'Position', [1600, 270, 1650, 360]);

add_block('simulink/Sinks/To Workspace', [mdl '/Log_True_Pose'], ...
    'VariableName', 'sl_true_pose', 'SaveFormat', 'Array', 'Position', [1600, 135, 1705, 163]);
add_block('simulink/Sinks/To Workspace', [mdl '/Log_Wheel_Odom'], ...
    'VariableName', 'sl_wheel_pose', 'SaveFormat', 'Array', 'Position', [1600, 190, 1705, 218]);
add_block('simulink/Sinks/To Workspace', [mdl '/Log_EKF_Pose'], ...
    'VariableName', 'sl_ekf_pose', 'SaveFormat', 'Array', 'Position', [1600, 245, 1705, 273]);
add_block('simulink/Sinks/To Workspace', [mdl '/Log_Distance'], ...
    'VariableName', 'sl_distance', 'SaveFormat', 'Array', 'Position', [1600, 385, 1700, 413]);

add_block(sys_blk, [mdl '/Live_2D_Car_Animation'], ...
    'System', 'Sys_LiveVisualizer', ...
    'SimulateUsing', 'Interpreted execution', ...
    'BackgroundColor', 'cyan', ...
    'Position', [1270, 310, 1500, 445]);

%% 4. Wire All Signal Lines with Autorouting
ar = {'autorouting', 'on'};

% Controller -> Plant
add_line(mdl, 'Mission_and_Stanley_Controller/1', 'Vehicle_4WD_SkidSteer_Plant/1', ar{:});
add_line(mdl, 'Mission_and_Stanley_Controller/2', 'Vehicle_4WD_SkidSteer_Plant/2', ar{:});

% Plant -> Sensors
add_line(mdl, 'Vehicle_4WD_SkidSteer_Plant/1', 'Sensors_Encoders_IMU_ToF/1', ar{:});
add_line(mdl, 'Vehicle_4WD_SkidSteer_Plant/2', 'Sensors_Encoders_IMU_ToF/2', ar{:});
add_line(mdl, 'Vehicle_4WD_SkidSteer_Plant/3', 'Sensors_Encoders_IMU_ToF/3', ar{:});

% Sensors -> Wheel Odometry & EKF
add_line(mdl, 'Sensors_Encoders_IMU_ToF/1', 'Wheel_Odometry_RK2/1', ar{:});
add_line(mdl, 'Wheel_Odometry_RK2/2',       'EKF_5State_2D_Localization/1', ar{:});
add_line(mdl, 'Sensors_Encoders_IMU_ToF/2', 'EKF_5State_2D_Localization/2', ar{:});

% Closed-loop feedback via Unit Delays -> Controller
add_line(mdl, 'EKF_5State_2D_Localization/2', 'Delay_EKF_Pose/1', ar{:});
add_line(mdl, 'Delay_EKF_Pose/1',             'Mission_and_Stanley_Controller/1', ar{:});

add_line(mdl, 'EKF_5State_2D_Localization/3', 'Delay_EKF_Speed/1', ar{:});
add_line(mdl, 'Delay_EKF_Speed/1',            'Mission_and_Stanley_Controller/2', ar{:});

add_line(mdl, 'Sensors_Encoders_IMU_ToF/3',   'Delay_ToF_Range/1', ar{:});
add_line(mdl, 'Delay_ToF_Range/1',            'Mission_and_Stanley_Controller/3', ar{:});

% Logging & Scopes
add_line(mdl, 'Vehicle_4WD_SkidSteer_Plant/1', 'Scope_Poses/1', ar{:});
add_line(mdl, 'Wheel_Odometry_RK2/1',          'Scope_Poses/2', ar{:});
add_line(mdl, 'EKF_5State_2D_Localization/1',  'Scope_Poses/3', ar{:});

add_line(mdl, 'Vehicle_4WD_SkidSteer_Plant/1', 'Log_True_Pose/1', ar{:});
add_line(mdl, 'Wheel_Odometry_RK2/1',          'Log_Wheel_Odom/1', ar{:});
add_line(mdl, 'EKF_5State_2D_Localization/1',  'Log_EKF_Pose/1', ar{:});
add_line(mdl, 'EKF_5State_2D_Localization/4',  'Log_Distance/1', ar{:});

add_line(mdl, 'Mission_and_Stanley_Controller/1', 'Scope_Control_and_ToF/1', ar{:});
add_line(mdl, 'Mission_and_Stanley_Controller/2', 'Scope_Control_and_ToF/2', ar{:});
add_line(mdl, 'Mission_and_Stanley_Controller/3', 'Scope_Control_and_ToF/3', ar{:});
add_line(mdl, 'Sensors_Encoders_IMU_ToF/3',       'Scope_Control_and_ToF/4', ar{:});

% Wire Live 2D Car Animation block (opens automatically when clicking Run in Simulink GUI!)
add_line(mdl, 'Vehicle_4WD_SkidSteer_Plant/1',    'Live_2D_Car_Animation/1', ar{:});
add_line(mdl, 'Wheel_Odometry_RK2/1',             'Live_2D_Car_Animation/2', ar{:});
add_line(mdl, 'EKF_5State_2D_Localization/1',     'Live_2D_Car_Animation/3', ar{:});
add_line(mdl, 'Sensors_Encoders_IMU_ToF/3',       'Live_2D_Car_Animation/4', ar{:});
add_line(mdl, 'Mission_and_Stanley_Controller/2', 'Live_2D_Car_Animation/5', ar{:});

save_system(mdl, slx_path);
fprintf('Saved Simulink model: %s\n', slx_path);

% Export diagram image of the Simulink model for the Technical Report
try
    print(['-s' mdl], '-dpng', '-r180', fullfile(fig_dir, 'simulink_block_diagram.png'));
    fprintf('Exported Simulink diagram PNG.\n');
catch ME
    fprintf('Diagram print note: %s\n', ME.message);
end

%% 5. Simulate the .slx Model End-to-End & Verify Accuracy
fprintf('Running Simulink simulation sim(''%s'')...\n', mdl);
simOut = sim(mdl);

% Reshape [3x1xN] or [Nx3] logged arrays safely
tp = squeeze(simOut.sl_true_pose);  if size(tp, 1) == 3, tp = tp'; end
wp = squeeze(simOut.sl_wheel_pose); if size(wp, 1) == 3, wp = wp'; end
ep = squeeze(simOut.sl_ekf_pose);   if size(ep, 1) == 3, ep = ep'; end
dist_vec = squeeze(simOut.sl_distance);

wheel_err_cm = 100.0 * hypot(wp(:,1) - tp(:,1), wp(:,2) - tp(:,2));
ekf_err_cm   = 100.0 * hypot(ep(:,1) - tp(:,1), ep(:,2) - tp(:,2));

fprintf('\n=== SIMULINK (.slx) VERIFICATION RESULTS (Task 2) ===\n');
fprintf('  Final True Pose         : X = %.2f m, Y = %.3f m, Yaw = %.2f deg\n', ...
    tp(end,1), tp(end,2), rad2deg(tp(end,3)));
fprintf('  EKF Distance Traveled   : %.2f m\n', dist_vec(end));
fprintf('  Simulink Wheel Odom RMSE: %.2f cm (Max = %.2f cm)\n', ...
    sqrt(mean(wheel_err_cm.^2)), max(wheel_err_cm));
fprintf('  Simulink 2D EKF RMSE    : %.2f cm (Max = %.2f cm)\n', ...
    sqrt(mean(ekf_err_cm.^2)), max(ekf_err_cm));

close_system(mdl, 0);

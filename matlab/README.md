# MATLAB & Simulink Autonomous Vehicle Simulation (Section 5.7 Bonus)

Complete **MATLAB R2024b** and **Simulink (`.slx`)** modeling, state estimation, and closed-loop task simulation for the **MCT443s Autonomous Mobile Robot**, matching the physical dimensions in [`auto_robot.urdf`](../src/auto_robot_modelling/urdf/auto_robot.urdf) (`r = 0.034 m`, `L = 0.2697 m`, `width = 0.27 m`) and mirroring the ROS 2 localization equations in [`auto_robot_localization`](../src/auto_robot_localization).

---

## 1. Included Models & Modules

### Simulink Closed-Loop Block Diagram
- **[`auto_robot_simulink.slx`](auto_robot_simulink.slx)** — Discrete-time (`50 Hz`, `dt = 0.02 s`) closed-loop Simulink model connecting 5 modular subsystem blocks (`Sys_MissionStanley`, `Sys_VehiclePlant4WD`, `Sys_SensorSuite`, `Sys_WheelOdometry`, and `Sys_EkfLocalization`) with live `Scope` displays and workspace loggers.
- **[`build_simulink_model.m`](build_simulink_model.m)** — Programmatically rebuilds `auto_robot_simulink.slx` from scratch, exports the block-diagram figure, and runs `sim('auto_robot_simulink')` to print verification RMSEs.

![Simulink Block Diagram](figures/simulink_block_diagram.png)

### Core Mathematical & Simulation Scripts
| File | Role |
| :--- | :--- |
| [`robot_params.m`](robot_params.m) | Vehicle geometry (`r = 0.034 m`, `L = 0.2697 m`), 4WD skid-steer slip factor (`0.765`), sensor noise/covariances, and Stanley gains |
| [`vehicle_plant_step.m`](vehicle_plant_step.m) | 4WD differential-drive plant with 1st-order motor dynamics (`tau = 0.06 s`) and lateral skid-steer tire scrub |
| [`sensor_suite_step.m`](sensor_suite_step.m) | Simulates 720-CPR quadrature wheel encoders, MPU6050 IMU (gyro + DMP yaw), VL53L0X ToF cone ray-casting, and BEV camera errors |
| [`wheel_odometry_step.m`](wheel_odometry_step.m) | 2nd-order Runge-Kutta (midpoint) wheel-encoder dead-reckoning |
| [`ekf_localization_step.m`](ekf_localization_step.m) | **5-State Planar Extended Kalman Filter** ($\mathbf{x} = [x, y, \theta, v, \omega]^T$) with analytical Jacobian $F_k$ and Joseph-form covariance updates |
| [`mission_stanley_step.m`](mission_stanley_step.m) | VL53L0X ToF obstacle-triggered lane-switching executive (cosine S-curves) + **Stanley lateral/heading control law** |
| [`simulate_task.m`](simulate_task.m) | Closed-loop simulation engine for Task 1 (`task_id = 1`) and Task 2 (`task_id = 2`) |
| **[`run_all_tasks.m`](run_all_tasks.m)** | **Main entry script:** simulates Task 1 & Task 2, checks lane/obstacle clearances, prints RMSE tables, and exports figures |

---

## 2. How to Run & Watch the Car Live in MATLAB & Simulink (R2024b)

### Option A: Watch the Live 2D Animated Car Simulation in MATLAB!
Open MATLAB, set Current Folder to `autonomous_lane_follower/matlab`, and run:
```matlab
animate_robot_simulation(2)   % Watch Task 2: Two-Lane Obstacle Avoidance & Lane Switching live!
animate_robot_simulation(1)   % Watch Task 1: 10 m Single-Lane Following live!
```
This opens a live 2-panel simulation window with a close-up follow-camera showing the **4-wheel car, rotating chassis, VL53L0X ToF laser cone (flashing red on obstacle detection), the drifting orange Wheel-Odometry ghost car, and your locked green 2D EKF car**, plus a full 10 m track minimap below.

![Live 2D Car Simulation View](figures/matlab_task2_live_car_view.png)

### Option B: Run Both Tasks & Export Summary Figures
```matlab
run_all_tasks
```

### Option C: Open & Run the Simulink Model Interactively (With Live Car Animation!)
```matlab
open_system('auto_robot_simulink.slx')
```
- Click the green **Run** button in Simulink — **`Live_2D_Car_Animation`** pops up automatically and animates the car live as Simulink runs!
- Double-click **`Scope_Poses`** to compare True Pose vs. Raw Wheel Odometry vs. 5-State 2D EKF Pose, or **`Scope_Control_and_ToF`** to inspect Stanley steering commands and VL53L0X ToF obstacle range.
- To switch the Simulink model between **Task 1** (single lane) and **Task 2** (two-lane obstacle avoidance), double-click each colored block and set `TaskID` to `1` or `2`.

---

## 3. Simulation Results Summary

| Task & Estimator | Completion Time | Tape Touched? | Position RMSE | Max Position Error | Heading ($\theta$) RMSE |
| :--- | :---: | :---: | :---: | :---: | :---: |
| **Task 1** — Raw 4WD Wheel Odometry | `31.68 s` | `No` | `5.80 cm` | `10.30 cm` | `0.31°` |
| **Task 1** — **5-State 2D EKF Fusion** | `31.68 s` | `No` | **`5.46 cm`** | **`9.68 cm`** | **`0.13°`** |
| **Task 2** — Raw 4WD Wheel Odometry | `32.08 s` | `No` *(22.1 cm obs. clearance)* | `15.19 cm` | `27.19 cm` | `4.17°` |
| **Task 2** — **5-State 2D EKF Fusion** | `32.08 s` | `No` *(22.1 cm obs. clearance)* | **`3.51 cm`** | **`5.98 cm`** | **`0.21°`** |
| **Task 2 (Simulink `.slx`)** — **2D EKF** | `35.00 s` | `No` | **`3.89 cm`** | **`6.06 cm`** | — |

### Task 1: 10 m Single-Lane Following
![Task 1 MATLAB Results](figures/matlab_task1_lane_following.png)

### Task 2: 10 m Two-Lane Obstacle Avoidance & EKF Sensor Fusion
![Task 2 MATLAB Results](figures/matlab_task2_obstacle_avoidance_ekf.png)

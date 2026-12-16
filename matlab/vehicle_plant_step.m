function [true_state, dphi_L_true, dphi_R_true] = vehicle_plant_step(true_state, cmd_v, cmd_omega, P)
%VEHICLE_PLANT_STEP 4WD skid-steer vehicle dynamics + tire slip kinematics.
%   true_state = [x; y; theta; v_actual; omega_wheel_actual]
%   Models 1st-order DC motor velocity loop and 4-wheel lateral skid-steer slip.

    % Clamp commanded velocities to hardware limits
    v_des = min(max(cmd_v, -P.v_max), P.v_max);
    w_des = min(max(cmd_omega, -P.omega_max), P.omega_max);

    % 1st-order closed-loop wheel PID response (ESP32 100 Hz motor loop)
    alpha_m = P.dt / (P.motor_tau + P.dt);
    v_act = true_state(4) + alpha_m * (v_des - true_state(4));
    w_wheel = true_state(5) + alpha_m * (w_des - true_state(5));

    % Differential wheel linear displacements and true wheel angle increments
    v_L = v_act - 0.5 * w_wheel * P.track_width;
    v_R = v_act + 0.5 * w_wheel * P.track_width;
    dphi_L_true = (v_L * P.dt) / P.wheel_radius;
    dphi_R_true = (v_R * P.dt) / P.wheel_radius;

    % Physical chassis rotation accounts for 4WD rectangular skid-steer tire scrub
    w_chassis = P.skid_yaw_efficiency * w_wheel;

    % RK2 midpoint integration of true physical vehicle pose
    theta = true_state(3);
    dyaw = w_chassis * P.dt;
    mid_yaw = theta + 0.5 * dyaw;

    x_next = true_state(1) + v_act * P.dt * cos(mid_yaw);
    y_next = true_state(2) + v_act * P.dt * sin(mid_yaw);
    theta_next = wrap_to_pi(theta + dyaw);

    true_state = [x_next; y_next; theta_next; v_act; w_wheel];
end

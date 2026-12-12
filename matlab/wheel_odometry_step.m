function odom = wheel_odometry_step(odom, dphi_L, dphi_R, P)
%WHEEL_ODOMETRY_STEP 2nd-order Runge-Kutta differential-drive wheel odometry.
%   Mirrors auto_robot_localization/kinematics.py (WheelOdometryModel).
%   odom struct fields: x, y, yaw, vx, wz, distance

    ds_L = P.wheel_radius * dphi_L;
    ds_R = P.wheel_radius * dphi_R;

    ds   = 0.5 * (ds_R + ds_L);
    dyaw = (ds_R - ds_L) / P.track_width;

    mid_yaw = odom.yaw + 0.5 * dyaw;
    odom.x   = odom.x + ds * cos(mid_yaw);
    odom.y   = odom.y + ds * sin(mid_yaw);
    odom.yaw = wrap_to_pi(odom.yaw + dyaw);

    odom.vx = ds / P.dt;
    odom.wz = dyaw / P.dt;
    odom.distance = odom.distance + abs(ds);
end

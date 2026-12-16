function a = wrap_to_pi(angle)
%WRAP_TO_PI Wrap angle(s) in radians to (-pi, pi].
    a = mod(angle + pi, 2.0 * pi) - pi;
    a(a == -pi) = pi;
end

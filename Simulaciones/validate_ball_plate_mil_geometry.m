function report = validate_ball_plate_mil_geometry()
% Check the supplied three-point plane equations and hollow-ball factor.
p = ball_plate_mil_params();
H = p.geometry.height_from_slope_m;
test_slope = [0.012; -0.008];
d = H * test_slope;
tilt_deg = ball_plate_tilt_from_heights(d, p);
recovered_d = ball_plate_ik_heights(tilt_deg, p);
acceleration_m_s2 = -p.ball.accel_factor * p.g .* sind(tilt_deg);

assert(norm(recovered_d - d, inf) < 1e-12, ...
    'Three-joint geometry round trip failed.');
assert(abs(p.ball.accel_factor - 3/5) < 1e-12, ...
    'Thin-shell rolling factor must be 3/5.');
assert(all(abs(acceleration_m_s2) < p.g * 0.01), ...
    'Small-angle acceleration sanity check failed.');

report.height_from_slope_m = H;
report.test_heights_m = d;
report.recovered_tilt_deg = tilt_deg;
report.hollow_ball_accel_factor = p.ball.accel_factor;
report.acceleration_m_s2 = acceleration_m_s2;
report.ball_properties_confirmed = p.ball.confirmed;
fprintf('Consistencia de la relación nominal altura-inclinación: correcta.\n');
fprintf('Factor de rodadura de cáscara delgada asumido = %.3f; bola confirmada = %d.\n', ...
    p.ball.accel_factor,p.ball.confirmed);
fprintf('Inclinaciones de prueba [alpha beta] = [%.5f %.5f] grados.\n', ...
    tilt_deg(1), tilt_deg(2));
end

function alpha_beta_deg = ball_plate_tilt_from_heights(d_m, p)
% Nominal-XY plane map from moving-joint heights [m] to angles [degrees].
% Use ball_plate_tilt_from_servos for exact rigid-body linkage FK.
if nargin < 2
    p = ball_plate_mil_params();
end
if numel(d_m) ~= 2 || any(~isfinite(d_m(:)))
    error('d_m must contain two finite moving-joint heights in metres.');
end
R = p.geometry.joint_radius_m;
d1 = d_m(1);
d2 = d_m(2);
a = -(d1 + d2) / (3 * R);
b = (d1 - d2) / (sqrt(3) * R);
alpha_beta_deg = atand([a; b]);
end

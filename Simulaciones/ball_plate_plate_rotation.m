function rotation = ball_plate_plate_rotation(alpha_beta_deg)
% Rotation from platform coordinates to base coordinates for the slope
% convention z=a*x+b*y+c, alpha=atan(a), beta=atan(b), angles in degrees.
if numel(alpha_beta_deg) ~= 2 || any(~isfinite(alpha_beta_deg(:)))
    error('alpha_beta_deg must contain two finite angles in degrees.');
end
alpha = alpha_beta_deg(1);
beta = alpha_beta_deg(2);
phi = atand(tand(beta) * cosd(alpha));
theta = -alpha;
rotation_y = [cosd(theta), 0, sind(theta); ...
              0, 1, 0; ...
              -sind(theta), 0, cosd(theta)];
rotation_x = [1, 0, 0; ...
              0, cosd(phi), -sind(phi); ...
              0, sind(phi), cosd(phi)];
rotation = rotation_y * rotation_x;
end

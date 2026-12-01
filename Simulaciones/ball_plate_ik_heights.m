function d_m = ball_plate_ik_heights(alpha_beta_deg, p)
% Inverse map from [alpha; beta] in degrees to moving-joint heights [m].
if nargin < 2
    p = ball_plate_mil_params();
end
if numel(alpha_beta_deg) ~= 2 || any(~isfinite(alpha_beta_deg(:)))
    error('alpha_beta_deg must contain two finite angles in degrees.');
end
slopes = tand(alpha_beta_deg(:));
d_m = p.geometry.height_from_slope_m * slopes;
end

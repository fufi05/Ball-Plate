function [acceleration_m_s2, linear_gain_m_s2_per_deg] = ball_plate_ball_acceleration(tilt_deg, force_N, p)
% Rolling-ball acceleration; tilt interfaces in degrees, force in newtons.
if nargin < 3
    p = ball_plate_mil_params();
end
if numel(tilt_deg) ~= 2 || numel(force_N) ~= 2 || ...
        any(~isfinite(tilt_deg(:))) || any(~isfinite(force_N(:)))
    error('Inclinación y fuerza deben contener dos valores finitos.');
end
if ~isscalar(p.ball.mass_kg) || ~isfinite(p.ball.mass_kg) || p.ball.mass_kg <= 0 || ...
        ~isscalar(p.ball.radius_m) || ~isfinite(p.ball.radius_m) || p.ball.radius_m <= 0 || ...
        ~isscalar(p.ball.inertia_kgm2) || ~isfinite(p.ball.inertia_kgm2) || ...
        p.ball.inertia_kgm2 < 0
    error('Propiedades de la bola final incompletas o físicamente inválidas.');
end
factor = 1/(1+p.ball.inertia_kgm2/(p.ball.mass_kg*p.ball.radius_m^2));
acceleration_m_s2 = -factor*p.g*sind(tilt_deg(:)) + ...
    factor*force_N(:)/p.ball.mass_kg;
linear_gain_m_s2_per_deg = -factor*p.g*pi/180;
end

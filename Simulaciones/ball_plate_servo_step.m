function [state_next_deg, joint_angle_deg, diagnostic] = ball_plate_servo_step(command_deg, state_deg, Ts, p)
% Calibrated-command servo model with position/rate/deadband limits.
if numel(command_deg) ~= 2 || numel(state_deg) ~= 2 || ...
        any(~isfinite(command_deg(:))) || any(~isfinite(state_deg(:)))
    error('Comando y estado deben contener dos valores finitos [deg].');
end
if ~isscalar(Ts) || ~isfinite(Ts) || Ts <= 0
    error('Ts debe ser un escalar positivo en segundos.');
end
fields = [p.actuator.tau_s(:); p.actuator.deadband_deg(:); ...
    p.actuator.rate_limit_deg_s(:); p.actuator.command_min_deg(:); ...
    p.actuator.command_max_deg(:); p.actuator.command_gain_deg_per_deg(:); ...
    p.actuator.command_offset_deg(:)];
if any(~isfinite(fields))
    error('Identificación de servo incompleta: tau, zona muerta, tasa y calibración son NaN.');
end
if any(p.actuator.tau_s <= 0) || any(p.actuator.rate_limit_deg_s <= 0) || ...
        any(p.actuator.command_min_deg >= p.actuator.command_max_deg) || ...
        any(p.actuator.command_gain_deg_per_deg == 0)
    error('Parámetros de servo inválidos.');
end

requested = command_deg(:);
limited = min(p.actuator.command_max_deg, ...
    max(p.actuator.command_min_deg, requested));
deadband_target = state_deg(:);
delta = limited-deadband_target;
active = abs(delta) > p.actuator.deadband_deg;
deadband_target(active) = deadband_target(active) + ...
    sign(delta(active)).*(abs(delta(active))-p.actuator.deadband_deg(active));
rate = (deadband_target-state_deg(:))./p.actuator.tau_s(:);
rate = min(p.actuator.rate_limit_deg_s(:), ...
    max(-p.actuator.rate_limit_deg_s(:), rate));
state_next_deg = state_deg(:) + Ts*rate;
state_next_deg = min(p.actuator.command_max_deg, ...
    max(p.actuator.command_min_deg, state_next_deg));
joint_angle_deg = p.actuator.command_offset_deg(:) + ...
    p.actuator.command_gain_deg_per_deg(:).*state_next_deg;
diagnostic.command_saturated_deg = requested-limited;
diagnostic.rate_deg_s = rate;
diagnostic.command_realizable_deg = state_next_deg;
end

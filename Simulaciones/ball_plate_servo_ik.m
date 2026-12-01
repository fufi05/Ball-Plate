function [joint_angle_deg, detail] = ball_plate_servo_ik(alpha_beta_deg, p, previous_deg)
% Exact per-rod closure IK. Angles at the interface are degrees.
if nargin < 2
    p = ball_plate_mil_params();
end
if nargin < 3 || isempty(previous_deg)
    previous_deg = p.actuator.joint_angle_neutral_deg;
end
require_geometry(p);
if numel(alpha_beta_deg) ~= 2 || any(~isfinite(alpha_beta_deg(:)))
    error('alpha_beta_deg must contain two finite angles in degrees.');
end
if numel(previous_deg) ~= 2 || any(~isfinite(previous_deg(:)))
    error('previous_deg must contain two finite joint angles in degrees.');
end

R = ball_plate_plate_rotation(alpha_beta_deg);
fixed_base = p.geometry.fixed_joint_base_m(:);
fixed_local = p.geometry.fixed_joint_platform_m(:);
moving_local = p.geometry.moving_joints_platform_m;
joint_angle_deg = zeros(2,1);
detail.rod_residual_m = zeros(2,1);
detail.singularity_index = zeros(2,1);
detail.branch_count = zeros(2,1);

for i = 1:2
    target = fixed_base + R * (moving_local(i,:).' - fixed_local);
    axis = p.actuator.servo_axis_base(i,:).';
    axis = axis / norm(axis);
    arm = p.actuator.servo_arm_vector_neutral_m(i,:).';
    arm_parallel = axis * dot(axis, arm);
    arm_perp = arm - arm_parallel;
    tangent = cross(axis, arm_perp);
    center_to_target = target - p.actuator.servo_pivot_base_m(i,:).' - arm_parallel;
    length = p.actuator.rod_length_center_to_center_m(i);

    coeff_cos = dot(center_to_target, arm_perp);
    coeff_sin = dot(center_to_target, tangent);
    rhs = (dot(center_to_target, center_to_target) + ...
        dot(arm_perp, arm_perp) - length^2) / 2;
    amplitude = hypot(coeff_cos, coeff_sin);
    if amplitude <= 1e-12
        error('ball_plate:Singular', ...
            'Rama %d singular: el brazo no genera variación de cierre.', i);
    end
    ratio = rhs / amplitude;
    if abs(ratio) > 1 + 1e-10
        error('ball_plate:Unreachable', ...
            'Rama %d fuera de alcance: no existe cierre para la inclinación solicitada.', i);
    end
    ratio = min(1, max(-1, ratio));
    phase = atan2d(coeff_sin, coeff_cos);
    offset = acosd(ratio);
    roots_deg = [phase + offset, phase - offset];

    candidates = [];
    for root_index = 1:numel(roots_deg)
        center = roots_deg(root_index);
        k_center = round((previous_deg(i)-center)/360);
        for k = k_center-2:k_center+2
            candidates(end+1) = center + 360*k; %#ok<AGROW>
        end
    end
    in_range = candidates >= p.actuator.joint_angle_min_deg(i) & ...
        candidates <= p.actuator.joint_angle_max_deg(i);
    detail.branch_count(i) = sum(in_range);
    if any(in_range)
        candidates = candidates(in_range);
        detail.within_joint_limits(i,1) = true;
    else
        detail.within_joint_limits(i,1) = false;
    end
    [~, selected] = min(abs(candidates - previous_deg(i)));
    angle = candidates(selected);
    endpoint = p.actuator.servo_pivot_base_m(i,:).' + arm_parallel + ...
        arm_perp*cosd(angle) + tangent*sind(angle);
    residual = norm(target-endpoint) - length;
    derivative = dot(target-endpoint, cross(axis, ...
        arm_perp*cosd(angle) + tangent*sind(angle))) / max(length, eps);
    detail.rod_residual_m(i) = residual;
    detail.singularity_index(i) = abs(derivative);
    if abs(derivative) <= 1e-8
        error('ball_plate:Singular', ...
            'Rama %d singular: derivada de cierre nula en la solución.', i);
    end
    if abs(residual) > 1e-9
        error('Rama %d: residuo de cierre excede tolerancia.', i);
    end
    joint_angle_deg(i) = angle;
end
end

function require_geometry(p)
required = [p.geometry.fixed_joint_base_m(:); ...
    p.geometry.fixed_joint_platform_m(:); ...
    p.geometry.moving_joints_platform_m(:); ...
    p.actuator.servo_pivot_base_m(:); p.actuator.servo_axis_base(:); ...
    p.actuator.servo_arm_vector_neutral_m(:); ...
    p.actuator.rod_length_center_to_center_m(:); ...
    p.actuator.joint_angle_neutral_deg(:); ...
    p.actuator.joint_angle_min_deg(:); p.actuator.joint_angle_max_deg(:)];
if any(~isfinite(required))
    error(['MIL físico bloqueado: faltan centros 3D de pivotes/uniones, ejes, ' ...
        'brazo vectorial neutro, longitudes centro-a-centro, neutros y límites.']);
end
axis_norm = sqrt(sum(p.actuator.servo_axis_base.^2,2));
if any(p.actuator.rod_length_center_to_center_m <= 0) || ...
        any(p.actuator.joint_angle_min_deg >= p.actuator.joint_angle_max_deg) || ...
        any(abs(axis_norm-1) > 1e-6)
    error('Geometría inválida: revise longitudes, límites y ejes unitarios.');
end
end

function [alpha_beta_deg, detail] = ball_plate_tilt_from_servos(joint_angle_deg, p, initial_guess_deg)
% Nonlinear FK: solve both rod closure equations for platform slope angles.
if nargin < 2
    p = ball_plate_mil_params();
end
if nargin < 3 || isempty(initial_guess_deg)
    initial_guess_deg = [0; 0];
end
if numel(joint_angle_deg) ~= 2 || any(~isfinite(joint_angle_deg(:)))
    error('joint_angle_deg must contain two finite angles in degrees.');
end
if numel(initial_guess_deg) ~= 2 || any(~isfinite(initial_guess_deg(:)))
    error('initial_guess_deg must contain two finite angles in degrees.');
end
check_geometry(p);

alpha_beta_deg = initial_guess_deg(:);
tol_m = 1e-9;
step_deg = 1e-3;
for iteration = 1:40
    residual = closure_residual(alpha_beta_deg, joint_angle_deg(:), p);
    if norm(residual, inf) <= tol_m
        break;
    end
    jacobian = zeros(2,2);
    for j = 1:2
        delta = zeros(2,1);
        delta(j) = step_deg;
        jacobian(:,j) = (closure_residual(alpha_beta_deg+delta, joint_angle_deg(:), p) ...
            - closure_residual(alpha_beta_deg-delta, joint_angle_deg(:), p)) ...
            / (2*step_deg);
    end
    if rcond(jacobian) < 1e-10
        error('FK singular: Jacobiano de cierre mal condicionado.');
    end
    correction = jacobian \ residual;
    scale = 1;
    improved = false;
    while scale >= 1/128
        candidate = alpha_beta_deg - scale*correction;
        candidate_residual = closure_residual(candidate, joint_angle_deg(:), p);
        if norm(candidate_residual) < norm(residual)
            alpha_beta_deg = candidate;
            improved = true;
            break;
        end
        scale = scale/2;
    end
    if ~improved
        error('FK no converge: no se encontró un paso de descenso.');
    end
end
residual = closure_residual(alpha_beta_deg, joint_angle_deg(:), p);
if norm(residual, inf) > tol_m
    error('FK no converge en 40 iteraciones; residuo %.3g m.', norm(residual, inf));
end
detail.iterations = iteration;
detail.rod_residual_m = residual;
detail.joint_heights_relative_to_fixed_m = moving_height(alpha_beta_deg, p);
end

function residual = closure_residual(tilt, joint_angle, p)
R = ball_plate_plate_rotation(tilt);
fixed = p.geometry.fixed_joint_base_m(:);
fixed_local = p.geometry.fixed_joint_platform_m(:);
moving = p.geometry.moving_joints_platform_m;
residual = zeros(2,1);
for i = 1:2
    target = fixed + R*(moving(i,:).' - fixed_local);
    axis = p.actuator.servo_axis_base(i,:).';
    axis = axis/norm(axis);
    arm = p.actuator.servo_arm_vector_neutral_m(i,:).';
    arm_rotated = arm*cosd(joint_angle(i)) + ...
        cross(axis,arm)*sind(joint_angle(i)) + ...
        axis*dot(axis,arm)*(1-cosd(joint_angle(i)));
    endpoint = p.actuator.servo_pivot_base_m(i,:).' + arm_rotated;
    residual(i) = norm(target-endpoint) - ...
        p.actuator.rod_length_center_to_center_m(i);
end
end

function heights = moving_height(tilt, p)
R = ball_plate_plate_rotation(tilt);
fixed = p.geometry.fixed_joint_base_m(:);
fixed_local = p.geometry.fixed_joint_platform_m(:);
moving = p.geometry.moving_joints_platform_m;
heights = zeros(2,1);
for i = 1:2
    target = fixed + R*(moving(i,:).' - fixed_local);
    heights(i) = target(3)-fixed(3);
end
end

function check_geometry(p)
needed = [p.geometry.fixed_joint_base_m(:); p.geometry.fixed_joint_platform_m(:); ...
    p.geometry.moving_joints_platform_m(:); p.actuator.servo_pivot_base_m(:); ...
    p.actuator.servo_axis_base(:); p.actuator.servo_arm_vector_neutral_m(:); ...
    p.actuator.rod_length_center_to_center_m(:)];
if any(~isfinite(needed))
    error('MIL físico bloqueado: faltan geometría 3D y longitudes de biela medidas.');
end
axis_norm = sqrt(sum(p.actuator.servo_axis_base.^2,2));
if any(p.actuator.rod_length_center_to_center_m <= 0) || ...
        any(abs(axis_norm-1)>1e-6)
    error('Geometría FK inválida: longitudes deben ser positivas y ejes unitarios.');
end
end

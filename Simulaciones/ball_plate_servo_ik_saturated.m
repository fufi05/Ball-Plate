function [joint_angle_deg, reachable_tilt_deg, detail] = ...
    ball_plate_servo_ik_saturated(requested_tilt_deg,p,previous_deg)
% Project an unreachable tilt command toward neutral before servo saturation.
if nargin < 2
    p = ball_plate_mil_params();
end
if nargin < 3 || isempty(previous_deg)
    previous_deg = p.actuator.joint_angle_neutral_deg;
end
requested_tilt_deg = requested_tilt_deg(:);
try
    [joint_angle_deg,detail_ik] = ...
        ball_plate_servo_ik(requested_tilt_deg,p,previous_deg);
    reachable_tilt_deg = requested_tilt_deg;
    detail.scale = 1;
    detail.ik = detail_ik;
    detail.workspace_residual_deg = zeros(2,1);
    return;
catch err
    if ~any(strcmp(err.identifier,{'ball_plate:Unreachable','ball_plate:Singular'}))
        rethrow(err);
    end
end

zero_tilt = zeros(2,1);
[~,~] = ball_plate_servo_ik(zero_tilt,p,previous_deg);
low = 0;
high = 1;
for iteration = 1:32
    scale = 0.5*(low+high);
    try
        [candidate,detail_ik] = ...
            ball_plate_servo_ik(scale*requested_tilt_deg,p,previous_deg);
        low = scale;
        best_joint = candidate;
        best_detail = detail_ik;
    catch err
        if any(strcmp(err.identifier,{'ball_plate:Unreachable','ball_plate:Singular'}))
            high = scale;
        else
            rethrow(err);
        end
    end
end
if low == 0
    error('No se encontró inclinación alcanzable desde la pose neutra.');
end
reachable_tilt_deg = low*requested_tilt_deg;
joint_angle_deg = best_joint;
detail.scale = low;
detail.ik = best_detail;
detail.workspace_residual_deg = requested_tilt_deg-reachable_tilt_deg;
detail.iterations = iteration;
end

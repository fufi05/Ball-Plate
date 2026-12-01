function [pid,K,Ad,Bd,observer_gain,kdeg,design] = ...
    ball_plate_physical_gains(p,Ts)
% Local physical-plant tuning using measured servo dynamics and exact FK.
if nargin < 2 || ~isscalar(Ts) || ~isfinite(Ts) || Ts<=0
    error('Ts debe ser un escalar positivo en segundos.');
end
if any(~isfinite(p.actuator.tau_s(:))) || any(p.actuator.tau_s(:)<=0)
    error('Identifique tau de cada servo antes de diseñar PID/LQR físicos.');
end
factor = 1/(1+p.ball.inertia_kgm2/(p.ball.mass_kg*p.ball.radius_m^2));
kdeg = factor*p.g*pi/180;

neutral_command = p.actuator.command_neutral_deg(:);
neutral_joint = p.actuator.command_offset_deg(:) + ...
    p.actuator.command_gain_deg_per_deg(:).*neutral_command;
[neutral_ik,~] = ball_plate_servo_ik([0;0],p,neutral_joint);
if norm(neutral_ik-neutral_joint,inf)>1e-4
    error('La solución IK neutra no coincide con los ángulos calibrados.');
end
tilt0 = ball_plate_tilt_from_servos(neutral_joint,p,[0;0]);
if norm(tilt0,inf)>1e-5
    error('La calibración neutra no genera plataforma nivelada.');
end

% Local map from calibrated servo-command degrees to platform degrees.
perturbation_deg = 0.01;
G = zeros(2,2);
for j=1:2
    delta=zeros(2,1); delta(j)=perturbation_deg;
    plus_joint = p.actuator.command_offset_deg(:) + ...
        p.actuator.command_gain_deg_per_deg(:).*(neutral_command+delta);
    minus_joint = p.actuator.command_offset_deg(:) + ...
        p.actuator.command_gain_deg_per_deg(:).*(neutral_command-delta);
    plus_tilt = ball_plate_tilt_from_servos(plus_joint,p,tilt0);
    minus_tilt = ball_plate_tilt_from_servos(minus_joint,p,tilt0);
    G(:,j)=(plus_tilt-minus_tilt)/(2*perturbation_deg);
end
if rcond(G)<1e-6
    error('La cinemática está singular cerca del neutro: Jacobiano tilt-servo no invertible.');
end

% PID pole placement for the slowest identified first-order servo pole.
tau=max(p.actuator.tau_s(:));
zeta=p.physical.pid_damping;
wn=p.physical.pid_natural_frequency_rad_s;
integral_pole=p.physical.pid_integral_pole_rad_s;
remaining_pole=1/tau-2*zeta*wn-integral_pole;
if zeta<1 || wn<=0 || integral_pole<=0 || remaining_pole<=0
    error('Sintonía PID inválida: polos elegidos deben ser reales y positivos.');
end
pole=[zeta*wn+wn*sqrt(zeta^2-1), ...
    zeta*wn-wn*sqrt(zeta^2-1),integral_pole,remaining_pole];
coeff_s2=tau*(pole(1)*pole(2)+pole(1)*pole(3)+pole(1)*pole(4)+ ...
    pole(2)*pole(3)+pole(2)*pole(4)+pole(3)*pole(4));
coeff_s1=tau*(pole(1)*pole(2)*pole(3)+pole(1)*pole(2)*pole(4)+ ...
    pole(1)*pole(3)*pole(4)+pole(2)*pole(3)*pole(4));
coeff_s0=tau*prod(pole);
pid.Kd=(coeff_s2/kdeg)*ones(2,1);
pid.Kp=(coeff_s1/kdeg)*ones(2,1);
pid.Ki=(coeff_s0/kdeg)*ones(2,1);

% LQR state: [ball position; ball velocity; servo command deviation; integral].
servo_pole=exp(-Ts./p.actuator.tau_s(:));
Ad=eye(8);
Ad(1:2,3:4)=Ts*eye(2);
Ad(1:2,5:6)=-0.5*kdeg*Ts^2*G;
Ad(3:4,5:6)=-kdeg*Ts*G;
Ad(5:6,5:6)=diag(servo_pole);
Ad(7:8,1:2)=Ts*eye(2);
Bd=zeros(8,2);
Bd(5:6,:)=diag(1-servo_pole)/G;
Q=p.physical.lqr_Q;
R=p.physical.lqr_R;
P=Q;
for iteration=1:10000
    S=R+Bd'*P*Bd;
    next=Ad'*P*Ad-Ad'*P*Bd*(S\(Bd'*P*Ad))+Q;
    if norm(next-P,'fro')<1e-10*max(1,norm(next,'fro'))
        P=next;
        break;
    end
    P=next;
end
if iteration==10000 || any(~isfinite(P(:)))
    error('No converge la ecuación de Riccati discreta del LQR físico.');
end
K=(R+Bd'*P*Bd)\(Bd'*P*Ad);
observer_pole=exp(-p.physical.observer_bandwidth_rad_s*Ts);
observer_gain=[2*(1-observer_pole);(1-observer_pole)^2/Ts];
design.servo_to_tilt_jacobian_deg_per_deg=G;
design.servo_time_constants_s=p.actuator.tau_s(:);
design.pid_poles_rad_s=pole(:);
design.pid_design_time_constant_s=tau;
design.lqr_closed_loop_poles=eig(Ad-Bd*K);
end

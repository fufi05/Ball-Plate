function report = validate_ball_plate_physical_mil()
% Code-consistency tests only. The fixture below is synthetic and is not the rig.
p = ball_plate_mil_params();
R = p.geometry.joint_radius_m;

% Verify documented height/slope signs and degree-valued interfaces.
tilt = [4;-3];
heights = ball_plate_ik_heights(tilt,p);
recovered = ball_plate_tilt_from_heights(heights,p);
assert(norm(recovered-tilt,inf)<1e-10);
assert(all(heights<0) && heights(1)~=heights(2));
assert(norm(ball_plate_ik_heights([0;0],p),inf)==0);
assert(R>0);
normal=ball_plate_plate_rotation(tilt)*[0;0;1];
assert(abs(-normal(1)/normal(3)-tand(tilt(1)))<1e-12);
assert(abs(-normal(2)/normal(3)-tand(tilt(2)))<1e-12);

% Synthetic non-singular 2-servo linkage: tests the solver, never plant data.
fixture = synthetic_fixture(p);
[neutral,neutral_detail] = ball_plate_servo_ik([0;0],fixture,[0;0]);
assert(norm(neutral,inf)<1e-8);
assert(max(abs(neutral_detail.rod_residual_m))<1e-9);
test_tilts = [1.5,-1.0; -1.0,0.5; 0.5,0.75];
round_trip_error = zeros(size(test_tilts,1),1);
for k=1:size(test_tilts,1)
    desired = test_tilts(k,:).';
    [joints,detail] = ball_plate_servo_ik(desired,fixture,[0;0]);
    [returned,fk_detail] = ball_plate_tilt_from_servos(joints,fixture,desired);
    round_trip_error(k)=norm(returned-desired,inf);
    assert(all(detail.within_joint_limits));
    assert(max(abs(detail.rod_residual_m))<1e-9);
    assert(max(abs(fk_detail.rod_residual_m))<1e-9);
    assert(round_trip_error(k)<1e-4);
end
[edge_joint,edge_tilt,projection]= ...
    ball_plate_servo_ik_saturated([20;5],fixture,[0;0]);
assert(projection.scale<1 && projection.scale>0);
[~,edge_closure]=ball_plate_servo_ik(edge_tilt,fixture,edge_joint);
assert(max(abs(edge_closure.rod_residual_m))<1e-9);

% Explicit degree convention and sign of the physical rolling acceleration.
ball = p;
ball.ball.mass_kg=0.010;
ball.ball.radius_m=0.015;
ball.ball.inertia_factor=0.4;
ball.ball.inertia_kgm2=ball.ball.inertia_factor*ball.ball.mass_kg*ball.ball.radius_m^2;
[accel,linear_gain]=ball_plate_ball_acceleration([0.5;-0.5],[0;0],ball);
assert(accel(1)<0 && accel(2)>0 && linear_gain<0);
assert(norm(accel-linear_gain*[0.5;-0.5],inf)<1e-5);
camera=p.camera;
camera.noise_std_m=0;
camera.quantization_m=0;
sensor_times=[0,0.1,0.2];
sensor_positions=[0,0.1,0.2;0,-0.1,-0.2];
measurement=ball_plate_camera_sample(sensor_times,sensor_positions,0.2,0.05,camera);
assert(norm(measurement-[0.15;-0.15],inf)<1e-12);

% Servo limits, rate limit, and deadband are applied in command coordinates.
servo=fixture;
servo.actuator.tau_s=[0.1;0.1];
servo.actuator.deadband_deg=[0;0];
servo.actuator.rate_limit_deg_s=[5;5];
servo.actuator.command_min_deg=[-15;-15];
servo.actuator.command_max_deg=[15;15];
servo.actuator.command_gain_deg_per_deg=[1;1];
servo.actuator.command_offset_deg=[0;0];
[next,~,diag]=ball_plate_servo_step([20;-20],[14.95;-14.95],1,servo);
assert(isequal(next,[15;-15]));
assert(isequal(diag.command_saturated_deg,[5;-5]));
servo.actuator.deadband_deg=[1;1];
[inside_deadband,~,~]=ball_plate_servo_step([0.5;-0.5],[0;0],0.01,servo);
assert(norm(inside_deadband,inf)==0);
narrow=fixture;
narrow.actuator.joint_angle_min_deg=[-1;-1];
narrow.actuator.joint_angle_max_deg=[1;1];
[~,limit_detail]=ball_plate_servo_ik([0.5;0.75],narrow,[0;0]);
assert(~all(limit_detail.within_joint_limits));

% Physical controller design uses the measured local kinematic Jacobian.
controller_fixture=fixture;
controller_fixture.actuator.command_neutral_deg=[0;0];
controller_fixture.actuator.command_gain_deg_per_deg=[1;1];
controller_fixture.actuator.command_offset_deg=[0;0];
controller_fixture.actuator.tau_s=[0.10;0.12];
[pid,K,Ad,Bd,~,kdeg,design]= ...
    ball_plate_physical_gains(controller_fixture,1/57.5);
pid_roots=roots([design.pid_design_time_constant_s,1, ...
    kdeg*pid.Kd(1),kdeg*pid.Kp(1),kdeg*pid.Ki(1)]);
assert(all(real(pid_roots)<0));
assert(max(abs(design.lqr_closed_loop_poles))<1);
assert(all(isfinite(K(:))) && all(isfinite(Ad(:))) && all(isfinite(Bd(:))));

% Reject unavailable physical geometry and a singular closure explicitly.
must_fail(@() ball_plate_servo_ik([0;0],p,[0;0]),'bloqueado');
singular=fixture;
singular.actuator.servo_pivot_base_m(1,:) = ...
    singular.geometry.fixed_joint_base_m + ...
    singular.geometry.moving_joints_platform_m(1,:) - ...
    singular.actuator.servo_arm_vector_neutral_m(1,:) - [0,0,0.05];
singular.actuator.rod_length_center_to_center_m(1)=0.05;
must_fail(@() ball_plate_servo_ik([0;0],singular,[0;0]),'singular');
must_fail(@() run_ball_plate_physical_mil(false),'bloqueado');

report.height_round_trip_error_deg=norm(recovered-tilt,inf);
report.synthetic_ik_fk_error_deg=round_trip_error;
report.synthetic_workspace_scale=projection.scale;
report.lqr_max_closed_loop_pole=max(abs(design.lqr_closed_loop_poles));
report.synthetic_fixture_is_physical=false;
report.ball_small_angle_error_m_s2=norm(accel-linear_gain*[0.5;-0.5],inf);
report.physical_mil_status='Bloqueado por parámetros del equipo no medidos';
fprintf('Pruebas de consistencia completadas; fixture cinemático sintético, no físico.\n');
fprintf('Máximo error IK-FK del fixture: %.3g grados.\n',max(round_trip_error));
fprintf('El runner físico rechaza la configuración incompleta como se esperaba.\n');
end

function p=synthetic_fixture(p)
p.geometry.fixed_joint_base_m=[0,0,0];
p.geometry.fixed_joint_platform_m=[0,0,0];
p.geometry.moving_joints_platform_m=[-0.10,0.0866,0; -0.10,-0.0866,0];
p.actuator.servo_axis_base=[0,0,1;0,0,1];
p.actuator.servo_arm_vector_neutral_m=[0.02,0,0;0.02,0,0];
v=[0,0.03,0.06;0,-0.03,0.06];
p.actuator.servo_pivot_base_m=p.geometry.moving_joints_platform_m- ...
    p.actuator.servo_arm_vector_neutral_m-v;
p.actuator.rod_length_center_to_center_m=sqrt(sum(v.^2,2));
p.actuator.joint_angle_neutral_deg=[0;0];
p.actuator.joint_angle_min_deg=[-30;-30];
p.actuator.joint_angle_max_deg=[30;30];
end

function must_fail(f,expected)
failed=false;
try
    f();
catch err
    failed=true;
    assert(~isempty(strfind(lower(err.message),lower(expected))), ...
        'Mensaje de error inesperado: %s',err.message);
end
assert(failed,'Se esperaba un error explícito: %s',expected);
end

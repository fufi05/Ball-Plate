function p = ball_plate_mil_params()
% Central parameter source for the ball-and-plate MIL.
% Lengths are SI unless a field explicitly says mm; interface angles are
% degrees. Unknown physical-unit geometry/calibration is deliberately NaN.

p.g = 9.81;                         % m/s^2
p.ball.mass_kg = 0.0027;           % unconfirmed reported value; parametric only
p.ball.radius_m = 0.020;           % unconfirmed reported value; parametric only
p.ball.inertia_factor = 2/3;       % provisional thin-shell hypothesis
p.ball.inertia_kgm2 = p.ball.inertia_factor * p.ball.mass_kg * p.ball.radius_m^2;
p.ball.accel_factor = 1 / (1 + p.ball.inertia_factor); % 3/5, rolling without slip
p.ball.confirmed = false;
p.ball.provenance = ['Reported earlier as 2.7 g / 20 mm / hollow; not verified ' ...
    'for the final ball. Replace mass, radius and inertia from measurements.'];

p.geometry.joint_radius_m = 0.078821;   % user-reported, not independently measured
p.geometry.servo_arm_m = 0.04446;       % user-reported, not independently measured
p.geometry.rod_length_m = 0.07383;      % user-reported; center-to-center unconfirmed
p.geometry.joint_radius_source = 'User-provided value; CAD reference differs.';
p.geometry.servo_arm_source = 'User-provided value; CAD reference does not define this arm.';
p.geometry.rod_length_source = 'User-provided value; CAD reference rods differ.';
p.geometry.confirmed = false;

% Joint order: fixed at (R,0), then moving at (-R/2,+sqrt(3)R/2)
% and (-R/2,-sqrt(3)R/2). d = H*slope, where slope=[tan(alpha);tan(beta)].
R = p.geometry.joint_radius_m;
p.geometry.height_from_slope_m = R * [-3/2, sqrt(3)/2; -3/2, -sqrt(3)/2];

% Exact two-servo/rod geometry in the base and platform frames. No assembled
% STEP or physical measurement supplies these values for the pictured rig.
p.geometry.fixed_joint_base_m = [nan, nan, nan];
p.geometry.fixed_joint_platform_m = [nan, nan, nan];
p.geometry.moving_joints_platform_m = nan(2,3);
p.actuator.servo_pivot_base_m = nan(2,3);
p.actuator.servo_axis_base = nan(2,3);
p.actuator.servo_arm_vector_neutral_m = nan(2,3);
p.actuator.rod_length_center_to_center_m = nan(2,1);
p.actuator.joint_angle_neutral_deg = nan(2,1);
p.actuator.joint_angle_min_deg = nan(2,1);
p.actuator.joint_angle_max_deg = nan(2,1);
p.actuator.command_neutral_deg = nan(2,1);
p.actuator.command_gain_deg_per_deg = nan(2,1);
p.actuator.command_offset_deg = nan(2,1);
p.actuator.command_min_deg = nan(2,1);
p.actuator.command_max_deg = nan(2,1);
p.actuator.geometry_provenance = ['Unknown for the physical unit. Measure centers ' ...
    'and axis directions; do not copy the three-actuator reference geometry.'];

% Provisional placeholders only; these are not MG996R specifications.
p.actuator.tau_s = [nan; nan];
p.actuator.deadband_deg = [nan; nan];
p.actuator.rate_limit_deg_s = [nan; nan];
p.actuator.identification_status = 'Provisional; identify each servo under load.';
p.actuator.confirmed = false;

p.camera.sample_rate_hz = 57.5;       % requested 55--60 fps, nominal value
p.camera.delay_s = 0.020;             % requested nominal camera delay
p.camera.noise_std_m = 0.0005;        % provisional image-to-position equivalent
p.camera.quantization_m = 0.001;      % provisional image-to-position equivalent
p.camera.random_seed = 17;
p.camera.pixel_to_m = [nan; nan];     % calibration not present in the reference
p.camera.calibration_status = 'Provisional pixel-to-metre scale; measure in situ.';
p.camera.confirmed = false;

p.sim.stop_time_s = 12;
p.sim.push_time_s = 3;
p.sim.push_duration_s = 0.05;         % provisional force-pulse duration
p.sim.push_force_N = [0.001; -0.0007]; % provisional; replace with measured impulse
p.sim.mass_factors = [0.75, 1, 1.25];
p.sim.radius_factors = [0.75, 1, 1.25];
p.sim.delay_factors = [0.75, 1, 1.25];
p.sim.initial_conditions_m = [0.04, -0.03, 0.00; ...
                              0.00,  0.025, -0.045];
p.sim.circle_radius_m = 0.02;         % provisional trajectory amplitude
p.sim.circle_period_s = 8;            % one cycle per simulation

p.level1.pid_damping = 0.9;
p.level1.pid_natural_frequency_rad_s = 1.5;
p.level1.pid_integral_pole_rad_s = 1.0;
p.level1.derivative_filter_rad_s = 12;
p.level1.lqr_Q = diag([100, 10, 25]);
p.level1.lqr_R = 1;
p.level1.observer_bandwidth_rad_s = 8;
p.level1.no_tilt_saturation = true;   % servo-space limits belong to physical MIL
p.physical.pid_damping = 1.1; % overdamped pole-placement parameter for real poles
p.physical.pid_natural_frequency_rad_s = 1.2; % provisional, retune after identification
p.physical.pid_integral_pole_rad_s = 0.8;
p.physical.derivative_filter_rad_s = 12;
p.physical.antiwindup_gain_s_inv = 2;
p.physical.lqr_Q = diag([300, 300, 40, 40, 2, 2, 150, 150]);
p.physical.lqr_R = diag([20, 20]);
p.physical.observer_bandwidth_rad_s = 8;
p.physical.tuning_status = ['Provisional starting design only; exact geometry and servo ' ...
    'identification are prerequisites for physical comparison.'];

% Reference-CAD facts, kept separate from physical-unit parameters.
p.reference_cad.units = 'mm (AP242 STEP SI_UNIT(.MILLI.,.METRE.))';
p.reference_cad.repository = 'Ball-Balancing-Robot-main.zip; read-only input';
p.reference_cad.top_panel_xy_extent_mm = [-68.8304, 86.25; -68.8140, 70.9816];
p.reference_cad.top_panel_radius_feature_mm = 71.25; % STEP geometric vector, not joint center
p.reference_cad.code_lp = 7.125; % source code value; unit is not declared
p.reference_cad.code_lb = 4.00; % source code value; unit is not declared
p.reference_cad.link1_step_envelope_mm = 75.0; % Link1 v7 STEP overall Y span
p.reference_cad.link2_step_envelope_mm = 50.0; % Link2 v9 STEP overall X span
p.reference_cad.kinematic_actuator_count = 3; % reference robotKinematics.py
end

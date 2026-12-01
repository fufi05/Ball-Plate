function p = ball_plate_mil_params()
% Central parameter source for the three-joint ball-and-plate MIL model.
% Lengths are SI unless a field explicitly says mm; all external angles
% are degrees. Values marked provisional must be replaced by measurements.

p.g = 9.81;                         % m/s^2
p.ball.mass_kg = 0.0027;           % supplied
p.ball.radius_m = 0.020;           % supplied
p.ball.inertia_factor = 2/3;       % thin hollow spherical shell: J/(m*r^2)
p.ball.inertia_kgm2 = p.ball.inertia_factor * p.ball.mass_kg * p.ball.radius_m^2;
p.ball.accel_factor = 1 / (1 + p.ball.inertia_factor); % 3/5, rolling without slip

p.geometry.joint_radius_m = 0.078821;   % supplied
p.geometry.servo_arm_m = 0.04446;       % supplied
p.geometry.rod_length_m = 0.07383;      % supplied; full linkage geometry still needed

% Joint order: fixed at (R,0), then moving at (-R/2,+sqrt(3)R/2)
% and (-R/2,-sqrt(3)R/2). d = H*slope, where slope=[tan(alpha);tan(beta)].
R = p.geometry.joint_radius_m;
p.geometry.height_from_slope_m = R * [-3/2, sqrt(3)/2; -3/2, -sqrt(3)/2];

% These two quantities require measurement/identification on the real rig.
% JheightServo maps servo deviations [deg] to moving-joint heights [mm].
p.actuator.height_jacobian_mm_per_deg = nan(2,2);
p.actuator.servo_neutral_deg = [nan; nan];

% Explicit provisional actuator assumptions, retained only to make
% replacement straightforward; they are not MG996R specifications.
p.actuator.tau_s = 0.10;              % provisional first-order time constant
p.actuator.deadband_deg = 0.0;        % provisional; characterize both directions
p.actuator.rate_limit_deg_s = 400;    % provisional
p.actuator.servo_min_deg = [-30; -30]; % provisional relative to calibrated neutral
p.actuator.servo_max_deg = [30; 30];   % provisional relative to calibrated neutral

p.camera.sample_rate_hz = 57.5;       % requested 55--60 fps, nominal value
p.camera.delay_s = 0.020;             % requested nominal camera delay
p.camera.noise_std_m = 0.0005;        % provisional image-to-position equivalent
p.camera.quantization_m = 0.001;      % provisional image-to-position equivalent
p.camera.random_seed = 17;

p.sim.stop_time_s = 8;
p.sim.push_time_s = 3;
p.sim.push_accel_m_s2 = [0; 0];       % set from measured push or use a defined impulse
p.sim.mass_variation = 0.25;          % requested +/-25% sweep
p.sim.radius_variation = 0.25;        % requested +/-25% sweep
p.sim.delay_variation_s = 0.25;       % fractional +/-25% around camera delay
end

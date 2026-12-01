function results = run_ball_plate_level1_mil(make_plots)
% Sampled Level-1 MIL: ideal plate tilt -> rolling ball -> camera/controller.
% This intentionally excludes the servo/linkage map; tilt effort is virtual.
if nargin < 1
    make_plots = true;
end
p = ball_plate_mil_params();
Ts = 1 / p.camera.sample_rate_hz;
if ~p.level1.no_tilt_saturation
    error('Level 1 assumes no virtual-tilt saturation; configure physical MIL later.');
end

results = struct('scenario', {}, 'controller', {}, 'initial_m', {}, ...
    'mass_kg', {}, 'radius_m', {}, 'delay_s', {}, 't', {}, 'position_m', {}, ...
    'velocity_m_s', {}, 'reference_m', {}, 'measured_m', {}, 'tilt_deg', {}, ...
    'metrics', {});
row = 0;
controllers = {'PID', 'LQR'};

% Regulation from three distinct initial positions.
for j = 1:size(p.sim.initial_conditions_m, 2)
    x0 = p.sim.initial_conditions_m(:,j);
    for c = 1:numel(controllers)
        row = row + 1;
        results(row) = simulate_case(p, controllers{c}, 'regulation', x0, ...
            1, 1, p.camera.delay_s);
    end
end

% Same trajectory and push conditions for both controllers.
for scenario = {'circle', 'push'}
    for c = 1:numel(controllers)
        row = row + 1;
        results(row) = simulate_case(p, controllers{c}, scenario{1}, [0;0], ...
            1, 1, p.camera.delay_s);
    end
end

% Full +/-25% corner/center sweep for mass, radius, and camera delay.
x0 = p.sim.initial_conditions_m(:,1);
for mf = p.sim.mass_factors
    for rf = p.sim.radius_factors
        for df = p.sim.delay_factors
            for c = 1:numel(controllers)
                row = row + 1;
                results(row) = simulate_case(p, controllers{c}, 'regulation', ...
                    x0, mf, rf, df * p.camera.delay_s);
            end
        end
    end
end

open_loop = open_loop_step(p, Ts);
output_dir = fullfile(fileparts(mfilename('fullpath')), 'resultados_nivel1');
if ~exist(output_dir, 'dir')
    [ok, message] = mkdir(output_dir);
    if ~ok
        error('No se pudo crear la carpeta de resultados: %s', message);
    end
end
write_metrics_csv(results, fullfile(output_dir, 'metricas_nivel1.csv'));
write_metrics_csv(results, fullfile(output_dir, 'metricas_nivel1.csv'));
save(fullfile(output_dir, 'datos_nivel1.mat'), 'results', 'open_loop', 'p');
if make_plots
    plot_level1(results, open_loop, output_dir);
end
fprintf('Simulación MIL de nivel 1 finalizada: %d casos; resultados: %s\n', ...
    numel(results), output_dir);
fprintf('Solo se modela inclinación ideal; no se modelan servos ni sus saturaciones.\n');
end

function result = simulate_case(p, controller, scenario, x0, mass_factor, radius_factor, delay_s)
Ts = 1 / p.camera.sample_rate_hz;
n = round(p.sim.stop_time_s / Ts) + 1;
t = (0:n-1) * Ts;
position = zeros(2,n);
velocity = zeros(2,n);
reference = zeros(2,n);
measurement = zeros(2,n);
tilt = zeros(2,n);
position(:,1) = x0;

mass = p.ball.mass_kg * mass_factor;
radius = p.ball.radius_m * radius_factor;
c_roll = p.ball.accel_factor;
kdeg = c_roll * p.g * pi / 180;
rng(p.camera.random_seed, 'twister');

pid = pid_gains(p, kdeg);
if strcmp(controller, 'LQR')
    lqr = lqr_gains(p, Ts, kdeg);
    observer_pole = exp(-p.level1.observer_bandwidth_rad_s * Ts);
    obs_gain = [2 * (1-observer_pole); (1-observer_pole)^2 / Ts];
    estimate = [x0(1), x0(2); 0, 0];
    integral_error = zeros(2,1);
else
    filtered_rate = zeros(2,1);
    previous_measurement = x0;
    integral_error = zeros(2,1);
end

for k = 1:n
    now = t(k);
    [r, rdot, racc] = reference_at(p, scenario, now);
    reference(:,k) = r;

    capture_time = max(0, now - delay_s);
    if k == 1
        captured_position = position(:,1);
    else
        captured_position = [ ...
            interp1(t(1:k), position(1,1:k), capture_time, 'linear'); ...
            interp1(t(1:k), position(2,1:k), capture_time, 'linear')];
    end
    noisy = captured_position + p.camera.noise_std_m * randn(2,1);
    if p.camera.quantization_m > 0
        measured = p.camera.quantization_m * round(noisy / p.camera.quantization_m);
    else
        measured = noisy;
    end
    measurement(:,k) = measured;

    if strcmp(controller, 'PID')
        if k == 1
            measured_rate = zeros(2,1);
        else
            raw_rate = (measured - previous_measurement) / Ts;
            filter_alpha = 1 - exp(-p.level1.derivative_filter_rad_s * Ts);
            filtered_rate = filtered_rate + filter_alpha * (raw_rate-filtered_rate);
            measured_rate = filtered_rate;
        end
        error = r - measured;
        integral_error = integral_error + Ts * error;
        tilt(:,k) = -pid.Kp * error - pid.Ki * integral_error ...
            + pid.Kd * measured_rate - racc / kdeg;
        previous_measurement = measured;
    else
        if k > 1
            Ad = [1, Ts; 0, 1];
            Bd = [-0.5*kdeg*Ts^2; -kdeg*Ts];
            for ax = 1:2
                estimate(:,ax) = Ad * estimate(:,ax) + Bd * tilt(ax,k-1);
            end
        end
        % Extrapolate the delayed camera position to the current time.
        predicted_accel = -kdeg * tilt(:,max(k-1,1));
        compensated = measured + estimate(2,:)' * delay_s ...
            + 0.5 * predicted_accel * delay_s^2;
        for ax = 1:2
            innovation = compensated(ax) - estimate(1,ax);
            estimate(:,ax) = estimate(:,ax) + obs_gain * innovation;
        end
        error_state = estimate(1,:)' - r;
        velocity_error = estimate(2,:)' - rdot;
        integral_error = integral_error + Ts * error_state;
        for ax = 1:2
            tilt(ax,k) = -racc(ax) / kdeg - lqr.K * ...
                [error_state(ax); velocity_error(ax); integral_error(ax)];
        end
    end

    if k < n
        force = zeros(2,1);
        if strcmp(scenario, 'push') && now >= p.sim.push_time_s ...
                && now < p.sim.push_time_s + p.sim.push_duration_s
            force = p.sim.push_force_N(:);
        end
        accel = -c_roll * p.g .* sind(tilt(:,k)) + c_roll * force / mass;
        position(:,k+1) = position(:,k) + Ts*velocity(:,k) + 0.5*Ts^2*accel;
        velocity(:,k+1) = velocity(:,k) + Ts*accel;
    end
end

metrics = calculate_metrics(p, scenario, t, position, reference, tilt, x0, Ts);
result = struct('scenario', scenario, 'controller', controller, ...
    'initial_m', x0, 'mass_kg', mass, 'radius_m', radius, 'delay_s', delay_s, ...
    't', t, 'position_m', position, 'velocity_m_s', velocity, ...
    'reference_m', reference, 'measured_m', measurement, 'tilt_deg', tilt, ...
    'metrics', metrics);
end

function gains = pid_gains(p, kdeg)
zeta = p.level1.pid_damping;
wn = p.level1.pid_natural_frequency_rad_s;
a = p.level1.pid_integral_pole_rad_s;
gains.Kd = (a + 2*zeta*wn) / kdeg;
gains.Kp = (wn^2 + 2*zeta*wn*a) / kdeg;
gains.Ki = a*wn^2 / kdeg;
end

function gains = lqr_gains(p, Ts, kdeg)
A = [1, Ts, 0; 0, 1, 0; Ts, 0, 1];
B = [-0.5*kdeg*Ts^2; -kdeg*Ts; 0];
Q = p.level1.lqr_Q;
R = p.level1.lqr_R;
P = Q;
for iteration = 1:10000
    denominator = R + B' * P * B;
    next = A' * P * A - (A' * P * B / denominator) * (B' * P * A) + Q;
    if norm(next-P, 'fro') <= 1e-11 * max(1, norm(next, 'fro'))
        P = next;
        break;
    end
    P = next;
end
if iteration == 10000 || any(~isfinite(P(:)))
    error('Discrete LQR Riccati iteration did not converge.');
end
gains.K = (R + B' * P * B) \ (B' * P * A);
end

function [r, rdot, racc] = reference_at(p, scenario, t)
if strcmp(scenario, 'circle')
    w = 2*pi / p.sim.circle_period_s;
    radius = p.sim.circle_radius_m;
    r = radius * [cos(w*t); sin(w*t)];
    rdot = radius*w * [-sin(w*t); cos(w*t)];
    racc = -radius*w^2 * [cos(w*t); sin(w*t)];
else
    r = zeros(2,1);
    rdot = zeros(2,1);
    racc = zeros(2,1);
end
end

function metrics = calculate_metrics(p, scenario, t, x, r, u, x0, Ts)
error = x-r;
error_norm = sqrt(sum(error.^2,1));
metrics.IAE_m_s = sum(error_norm) * Ts;
metrics.ISE_m2_s = sum(error_norm.^2) * Ts;
metrics.RMS_error_m = sqrt(mean(error_norm.^2));
metrics.max_error_m = max(error_norm);
metrics.steady_error_m = mean(error_norm(max(1,end-round(0.5/Ts)):end));
metrics.settling_time_s = NaN;
metrics.overshoot_pct = NaN;
if strcmp(scenario, 'regulation') || strcmp(scenario, 'push')
    tolerance = max(0.0005, 0.02 * norm(x0));
    outside = find(error_norm > tolerance);
    if isempty(outside)
        metrics.settling_time_s = 0;
    elseif outside(end) < numel(t)
        metrics.settling_time_s = t(outside(end)+1);
    end
    over = zeros(2,1);
    for ax = 1:2
        if x0(ax) > 0
            over(ax) = max(0, -min(x(ax,:))) / abs(x0(ax)) * 100;
        elseif x0(ax) < 0
            over(ax) = max(0, max(x(ax,:))) / abs(x0(ax)) * 100;
        end
    end
    metrics.overshoot_pct = max(over);
end
metrics.max_virtual_tilt_deg = max(max(abs(u)));
if numel(t) > 1
    metrics.max_virtual_tilt_rate_deg_s = max(max(abs(diff(u,1,2)))) / Ts;
else
    metrics.max_virtual_tilt_rate_deg_s = 0;
end
end

function output = open_loop_step(p, Ts)
t = 0:Ts:2;
linear = zeros(size(t));
nonlinear = zeros(size(t));
vlin = 0;
vnonlin = 0;
tilt_deg = 1;
gain = p.ball.accel_factor * p.g;
for k = 1:numel(t)-1
    angle = tilt_deg * (t(k) >= 0.2);
    alin = -gain * angle * pi / 180;
    anlin = -gain * sind(angle);
    linear(k+1) = linear(k) + Ts*vlin + 0.5*Ts^2*alin;
    nonlinear(k+1) = nonlinear(k) + Ts*vnonlin + 0.5*Ts^2*anlin;
    vlin = vlin + Ts*alin;
    vnonlin = vnonlin + Ts*anlin;
end
output.t = t;
output.tilt_deg = tilt_deg;
output.linear_x_m = linear;
output.nonlinear_x_m = nonlinear;
output.max_difference_m = max(abs(linear-nonlinear));
end

function write_metrics_csv(results, filename)
fid = fopen(filename, 'w');
if fid < 0
    error('No se pudo abrir el archivo de métricas: %s', filename);
end
cleanup = onCleanup(@() fclose(fid));
fprintf(fid, ['Escenario,Controlador,x_inicial_m,y_inicial_m,masa_kg,radio_m,' ...
    'retardo_camara_s,establecimiento_s,sobreimpulso_pct,error_estacionario_m,' ...
    'IAE_m_s,ISE_m2_s,error_RMS_m,error_maximo_m,inclinacion_virtual_max_deg,' ...
    'tasa_inclinacion_virtual_max_deg_s\n']);
for k = 1:numel(results)
    m = results(k).metrics;
    fprintf(fid, '%s,%s,%.8g,%.8g,%.8g,%.8g,%.8g,%.8g,%.8g,%.8g,%.8g,%.8g,%.8g,%.8g,%.8g,%.8g\n', ...
        scenario_label(results(k).scenario), results(k).controller, ...
        results(k).initial_m(1), results(k).initial_m(2), ...
        results(k).mass_kg, results(k).radius_m, results(k).delay_s, ...
        m.settling_time_s, m.overshoot_pct, m.steady_error_m, ...
        m.IAE_m_s, m.ISE_m2_s, m.RMS_error_m, m.max_error_m, ...
        m.max_virtual_tilt_deg, m.max_virtual_tilt_rate_deg_s);
end
clear cleanup;
end

function label = scenario_label(scenario)
switch scenario
    case 'regulation'
        label = 'Regulación';
    case 'circle'
        label = 'Trayectoria circular';
    case 'push'
        label = 'Empujón';
    otherwise
        error('Escenario desconocido: %s', scenario);
end
end

function plot_level1(results, open_loop, output_dir)
scenarios = {'regulation', 'circle', 'push'};
scenario_titles = {'Regulación', 'Seguimiento circular', 'Perturbación tipo empujón'};
figure('visible', 'off', 'Name', 'Posición de la bola');
set(gcf, 'Position', [100, 100, 1100, 900]);
for s = 1:numel(scenarios)
    subplot(3,1,s);
    for c = {'PID', 'LQR'}
        idx = find(strcmp({results.scenario}, scenarios{s}) ...
            & strcmp({results.controller}, c{1}), 1, 'first');
        if ~isempty(idx)
            plot(results(idx).t, results(idx).position_m(1,:), ...
                'DisplayName', [c{1} ' x']); hold on;
            plot(results(idx).t, results(idx).position_m(2,:), '--', ...
                'DisplayName', [c{1} ' y']);
        end
    end
    idx = find(strcmp({results.scenario}, scenarios{s}), 1, 'first');
    plot(results(idx).t, results(idx).reference_m(1,:), 'k:', ...
        'DisplayName', 'reference x');
    plot(results(idx).t, results(idx).reference_m(2,:), 'k-.', ...
        'DisplayName', 'reference y');
    grid on; ylabel('Posición [m]'); title(scenario_titles{s});
    legend({'PID x','PID y','LQR x','LQR y','Referencia x','Referencia y'}, ...
        'Location', 'southoutside', 'Orientation', 'horizontal');
end
xlabel('Tiempo [s]');
print(fullfile(output_dir, 'posiciones_nivel1.png'), '-dpng', '-r120');
close(gcf);

figure('visible', 'off', 'Name', 'Inclinación ideal');
for c = {'PID', 'LQR'}
    idx = find(strcmp({results.scenario}, 'regulation') ...
        & strcmp({results.controller}, c{1}), 1, 'first');
    if ~isempty(idx)
        plot(results(idx).t, results(idx).tilt_deg(1,:), ...
            'DisplayName', [c{1} ' alpha']); hold on;
        plot(results(idx).t, results(idx).tilt_deg(2,:), '--', ...
            'DisplayName', [c{1} ' beta']);
    end
end
grid on; xlabel('Tiempo [s]'); ylabel('Inclinación ideal [°]');
legend({'PID \alpha','PID \beta','LQR \alpha','LQR \beta'}, 'Location', 'northeast');
print(fullfile(output_dir, 'inclinacion_virtual_nivel1.png'), '-dpng', '-r120');
close(gcf);

figure('visible', 'off', 'Name', 'Comparación lineal y no lineal');
plot(open_loop.t, open_loop.linear_x_m*1000, ...
    open_loop.t, open_loop.nonlinear_x_m*1000, '--');
grid on; xlabel('Tiempo [s]'); ylabel('Posición x [mm]');
legend('Linealizado', 'No lineal', 'Location', 'northeast');
title(sprintf('Escalón de inclinación de 1°; diferencia máxima %.4g mm', ...
    open_loop.max_difference_m*1000));
print(fullfile(output_dir, 'respuesta_lineal_no_lineal.png'), '-dpng', '-r120');
close(gcf);
end

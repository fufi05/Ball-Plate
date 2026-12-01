function results = run_ball_plate_physical_mil(make_plots)
% Versioned sampled physical MIL: controller -> exact IK -> servos/rods ->
% FK tilt -> nonlinear ball -> delayed camera. All interface angles are deg.
if nargin < 1
    make_plots = true;
end
p = ball_plate_mil_params();
assert_physical_data(p);
Ts = 1/p.camera.sample_rate_hz;
[pid,lqrK,Ad,Bd,observerGain,kdeg,design] = ball_plate_physical_gains(p,Ts); %#ok<ASGLU>
scenarios = {'regulation', 'circle', 'push'};
results = struct('scenario', {}, 'controller', {}, 'initial_m', {}, ...
    'mass_kg', {}, 'radius_m', {}, 'delay_s', {}, 't', {}, ...
    'position_m', {}, 'reference_m', {}, 'tilt_deg', {}, ...
    'servo_command_deg', {}, 'servo_angle_deg', {}, ...
    'servo_command_saturation_deg', {}, 'tilt_workspace_residual_deg', {}, ...
    'metrics', {});

for j = 1:size(p.sim.initial_conditions_m,2)
    for c = {'PID', 'LQR'}
        results(end+1) = simulate_case(p,c{1},'regulation', ...
            p.sim.initial_conditions_m(:,j),1,1,p.camera.delay_s, ...
            pid,lqrK,observerGain,kdeg); %#ok<AGROW>
    end
end
for s = {'circle','push'}
    for c = {'PID','LQR'}
        results(end+1) = simulate_case(p,c{1},s{1},[0;0], ...
            1,1,p.camera.delay_s,pid,lqrK,observerGain,kdeg); %#ok<AGROW>
    end
end
for mf = p.sim.mass_factors
    for rf = p.sim.radius_factors
        for df = p.sim.delay_factors
            for c = {'PID','LQR'}
                results(end+1) = simulate_case(p,c{1},'regulation', ...
                    p.sim.initial_conditions_m(:,1),mf,rf,df*p.camera.delay_s, ...
                    pid,lqrK,observerGain,kdeg); %#ok<AGROW>
            end
        end
    end
end

outdir = fullfile(fileparts(mfilename('fullpath')),'resultados_mil_fisico');
if ~exist(outdir,'dir')
    [ok,message] = mkdir(outdir);
    if ~ok
        error('No se pudo crear %s: %s',outdir,message);
    end
end
write_metrics(results,fullfile(outdir,'metricas_mil_fisico.csv'), ...
    p.geometry.confirmed,p.actuator.confirmed,p.camera.confirmed,p.ball.confirmed);
save(fullfile(outdir,'datos_mil_fisico.mat'),'results','p','design');
if make_plots
    plot_results(results,outdir);
end
fprintf('MIL físico completado: %d casos paramétricos; resultados en %s\n', ...
    numel(results),outdir);
if ~p.ball.confirmed
    fprintf('Aviso: propiedades de bola no confirmadas; no son resultados de planta final.\n');
end
if ~p.camera.confirmed
    fprintf('Aviso: sensor parametrizado en metros; escala píxel-metro/ruido/retardo no confirmados.\n');
end
if ~p.geometry.confirmed || ~p.actuator.confirmed
    fprintf('Aviso: geometría o dinámica de actuador no está identificada experimentalmente.\n');
end
end

function assert_physical_data(p)
required = {
    'geometry.fixed_joint_base_m'
    'geometry.fixed_joint_platform_m'
    'geometry.moving_joints_platform_m'
    'actuator.servo_pivot_base_m'
    'actuator.servo_axis_base'
    'actuator.servo_arm_vector_neutral_m'
    'actuator.rod_length_center_to_center_m'
    'actuator.joint_angle_neutral_deg'
    'actuator.joint_angle_min_deg'
    'actuator.joint_angle_max_deg'
    'actuator.command_neutral_deg'
    'actuator.command_gain_deg_per_deg'
    'actuator.command_offset_deg'
    'actuator.command_min_deg'
    'actuator.command_max_deg'
    'actuator.tau_s'
    'actuator.deadband_deg'
    'actuator.rate_limit_deg_s'
    'camera.noise_std_m'
    'camera.quantization_m'
    'camera.delay_s'
    'camera.sample_rate_hz'
    };
missing = {};
for i = 1:numel(required)
    parts = strsplit(required{i},'.');
    value = p.(parts{1}).(parts{2});
    if any(~isfinite(value(:)))
        missing{end+1} = required{i}; %#ok<AGROW>
    end
end
if ~isempty(missing)
    error(['MIL físico bloqueado. No se sustituyen datos del equipo por la referencia. ' ...
        'Falta: %s'],strjoin(missing,', '));
end
if p.camera.sample_rate_hz < 55 || p.camera.sample_rate_hz > 60
    error('La frecuencia de cámara debe permanecer en el intervalo 55--60 fps.');
end
if any(p.camera.pixel_to_m(:)<=0) || p.camera.delay_s<0 || ...
        p.camera.noise_std_m<0 || p.camera.quantization_m<0
    error('Escala de cámara debe ser positiva; retardo, ruido y cuantización no negativos.');
end
if any(p.actuator.tau_s(:)<=0) || any(p.actuator.rate_limit_deg_s(:)<=0) || ...
        any(p.actuator.deadband_deg(:)<0) || ...
        any(p.actuator.command_min_deg(:)>=p.actuator.command_max_deg(:)) || ...
        any(p.actuator.command_gain_deg_per_deg(:)==0)
    error('Parámetros dinámicos, límites o calibración de servo inválidos.');
end
if ~isfinite(p.ball.mass_kg) || p.ball.mass_kg<=0 || ...
        ~isfinite(p.ball.radius_m) || p.ball.radius_m<=0 || ...
        ~isfinite(p.ball.inertia_kgm2) || p.ball.inertia_kgm2<0
    error('Propiedades físicas confirmadas de la bola son inválidas.');
end
joint_neutral = p.actuator.command_offset_deg(:) + ...
    p.actuator.command_gain_deg_per_deg(:).*p.actuator.command_neutral_deg(:);
if norm(joint_neutral-p.actuator.joint_angle_neutral_deg(:),inf)>1e-6
    error('La calibración servo neutra comando→eje no coincide con la pose geométrica neutra.');
end
if any(p.actuator.command_neutral_deg(:)<p.actuator.command_min_deg(:)) || ...
        any(p.actuator.command_neutral_deg(:)>p.actuator.command_max_deg(:))
    error('El comando neutro debe estar dentro de los límites identificados.');
end
joint_from_limits = p.actuator.command_offset_deg(:) + ...
    p.actuator.command_gain_deg_per_deg(:).*[ ...
    p.actuator.command_min_deg(:),p.actuator.command_max_deg(:)];
joint_low = min(joint_from_limits,[],2);
joint_high = max(joint_from_limits,[],2);
if any(joint_low<p.actuator.joint_angle_min_deg(:)) || ...
        any(joint_high>p.actuator.joint_angle_max_deg(:))
    error('Los límites de comando no están contenidos en los límites mecánicos de los servos.');
end
end

function result = simulate_case(p,controller,scenario,x0,mass_factor,radius_factor, ...
    delay_s,pid,lqrK,observerGain,kdeg)
Ts = 1/p.camera.sample_rate_hz;
n = round(p.sim.stop_time_s/Ts)+1;
t = (0:n-1)*Ts;
position = zeros(2,n); velocity = zeros(2,n); reference = zeros(2,n);
tilt = zeros(2,n); measured = zeros(2,n);
command = zeros(2,n); joint_angle = zeros(2,n);
tilt_workspace_residual = zeros(2,n);
servo_rate = zeros(2,n);
position(:,1) = x0;
command_state = p.actuator.command_neutral_deg(:);
joint_angle(:,1) = p.actuator.command_offset_deg(:) + ...
    p.actuator.command_gain_deg_per_deg(:).*command_state;
mass = p.ball.mass_kg*mass_factor;
radius = p.ball.radius_m*radius_factor;
inertia_factor = p.ball.inertia_kgm2/(p.ball.mass_kg*p.ball.radius_m^2);
pcase = p;
pcase.ball.mass_kg = mass;
pcase.ball.radius_m = radius;
pcase.ball.inertia_kgm2 = inertia_factor*mass*radius^2;
pcase.ball.accel_factor = 1/(1+pcase.ball.inertia_kgm2/(mass*radius^2));
rng(p.camera.random_seed,'twister');
integral_error = zeros(2,1);
estimate = [x0, zeros(2,1)];
previous_measurement = x0;
filtered_velocity = zeros(2,1);
for k = 1:n
    now = t(k);
    [r,rdot,racc] = ref_at(p,scenario,now);
    reference(:,k) = r;
    tilt(:,k) = ball_plate_tilt_from_servos(joint_angle(:,k),p, ...
        tilt(:,max(k-1,1)));

    measured(:,k)=ball_plate_camera_sample(t(1:k),position(:,1:k), ...
        now,delay_s,p.camera);
    accel_est = -pcase.ball.accel_factor*p.g*sind(tilt(:,k));
    if k == 1
        estimate = [measured(:,k),zeros(2,1)];
    else
        predicted = [estimate(:,1)+Ts*estimate(:,2)+0.5*Ts^2*accel_est, ...
            estimate(:,2)+Ts*accel_est];
        compensated = measured(:,k)+predicted(:,2)*delay_s + ...
            0.5*accel_est*delay_s^2;
        innovation = compensated-predicted(:,1);
        estimate = [predicted(:,1)+observerGain(1)*innovation, ...
            predicted(:,2)+(observerGain(2)*innovation).'];
        raw_velocity = (measured(:,k)-previous_measurement)/Ts;
        filter_alpha = 1-exp(-p.physical.derivative_filter_rad_s*Ts);
        filtered_velocity = filtered_velocity + ...
            filter_alpha*(raw_velocity-filtered_velocity);
    end
    previous_measurement = measured(:,k);
    error_position = r-measured(:,k);
    if strcmp(controller,'PID')
        integral_error = integral_error+Ts*error_position;
        tilt_request = -pid.Kp*error_position-pid.Ki*integral_error + ...
            pid.Kd*filtered_velocity-racc/kdeg;
    else
        state = [estimate(:,1)-r; estimate(:,2)-rdot; ...
            command_state-p.actuator.command_neutral_deg(:); integral_error];
        tilt_request = -lqrK*state-racc/kdeg;
    end
    [requested_joint,~,ik_projection] = ...
        ball_plate_servo_ik_saturated(tilt_request,p,joint_angle(:,k));
    tilt_workspace_residual(:,k)=ik_projection.workspace_residual_deg;
    requested_command = (requested_joint-p.actuator.command_offset_deg(:))./ ...
        p.actuator.command_gain_deg_per_deg(:);
    realizable_command = min(p.actuator.command_max_deg(:), ...
        max(p.actuator.command_min_deg(:),requested_command));
    command_saturation(:,k)=requested_command-realizable_command;
    realizable_joint = p.actuator.command_offset_deg(:) + ...
        p.actuator.command_gain_deg_per_deg(:).*realizable_command;
    effective_tilt = ball_plate_tilt_from_servos(realizable_joint,p,tilt(:,k));
    command(:,k) = realizable_command;
    if strcmp(controller,'PID')
        integral_error = integral_error + ...
            p.physical.antiwindup_gain_s_inv*Ts*(tilt_request-effective_tilt)./pid.Ki;
    else
        Ki_lqr = lqrK(:,7:8);
        integral_error = integral_error + Ts*(estimate(:,1)-r) + ...
            p.physical.antiwindup_gain_s_inv*Ts* ...
            (pinv(Ki_lqr)*(tilt_request-effective_tilt));
    end

    if k < n
        [command_state_next,joint_next,servo_diag] = ...
            ball_plate_servo_step(realizable_command,command_state,Ts,p);
        servo_rate(:,k) = p.actuator.command_gain_deg_per_deg(:).*servo_diag.rate_deg_s;
        command_state = command_state_next;
        joint_angle(:,k+1) = joint_next;
        tilt_next = ball_plate_tilt_from_servos(joint_next,p,tilt(:,k));
        force = zeros(2,1);
        if strcmp(scenario,'push') && now >= p.sim.push_time_s && ...
                now < p.sim.push_time_s+p.sim.push_duration_s
            force = p.sim.push_force_N(:);
        end
        accel = -pcase.ball.accel_factor*p.g*sind(tilt_next) + ...
            pcase.ball.accel_factor*force/mass;
        position(:,k+1) = position(:,k)+Ts*velocity(:,k)+0.5*Ts^2*accel;
        velocity(:,k+1) = velocity(:,k)+Ts*accel;
    end
end

metrics = case_metrics(t,position,reference,tilt,joint_angle,servo_rate,x0,Ts,scenario,p);
result = struct('scenario',scenario,'controller',controller,'initial_m',x0, ...
    'mass_kg',mass,'radius_m',radius,'delay_s',delay_s,'t',t, ...
    'position_m',position,'reference_m',reference,'tilt_deg',tilt, ...
    'servo_command_deg',command,'servo_angle_deg',joint_angle, ...
    'servo_command_saturation_deg',command_saturation, ...
    'tilt_workspace_residual_deg',tilt_workspace_residual,'metrics',metrics);
end

function [r,rdot,racc] = ref_at(p,scenario,t)
r = zeros(2,1); rdot = zeros(2,1); racc = zeros(2,1);
if strcmp(scenario,'circle')
    w = 2*pi/p.sim.circle_period_s; radius = p.sim.circle_radius_m;
    r = radius*[cos(w*t);sin(w*t)];
    rdot = radius*w*[-sin(w*t);cos(w*t)];
    racc = -radius*w^2*[cos(w*t);sin(w*t)];
end
end

function m = case_metrics(t,x,r,tilt,servo,rate,initial,Ts,scenario,p)
e = x-r; en = sqrt(sum(e.^2,1));
m.IAE_m_s = sum(en)*Ts;
m.ISE_m2_s = sum(en.^2)*Ts;
m.RMS_error_m = sqrt(mean(en.^2));
m.steady_error_m = mean(en(max(1,end-round(0.5/Ts)):end));
m.settling_time_s = NaN; m.overshoot_pct = NaN;
if any(strcmp(scenario,{'regulation','push'}))
    tol = max(0.0005,0.02*norm(initial));
    outside = find(en>tol);
    if isempty(outside), m.settling_time_s = 0;
    elseif outside(end)<numel(t), m.settling_time_s=t(outside(end)+1); end
    over = zeros(2,1);
    for ax=1:2
        if initial(ax)>0, over(ax)=max(0,-min(x(ax,:)))/abs(initial(ax))*100;
        elseif initial(ax)<0, over(ax)=max(0,max(x(ax,:)))/abs(initial(ax))*100; end
    end
    m.overshoot_pct=max(over);
end
m.max_platform_tilt_deg = max(max(abs(tilt)));
angle_excursion=abs(servo-p.actuator.joint_angle_neutral_deg(:));
m.max_servo1_angle_deg=max(angle_excursion(1,:));
m.max_servo2_angle_deg=max(angle_excursion(2,:));
m.max_servo1_rate_deg_s=max(abs(rate(1,:)));
m.max_servo2_rate_deg_s=max(abs(rate(2,:)));
end

function write_metrics(results,filename,geometry_confirmed,actuator_confirmed, ...
    camera_confirmed,ball_confirmed)
fid=fopen(filename,'w');
if fid<0, error('No se pudo crear CSV: %s',filename); end
cleanup=onCleanup(@()fclose(fid));
fprintf(fid,['Escenario,Controlador,x0_m,y0_m,masa_kg,radio_m,retardo_s,' ...
    'establecimiento_s,sobreimpulso_pct,error_estacionario_m,IAE_m_s,' ...
    'ISE_m2_s,error_RMS_m,inclinacion_plato_max_deg,angulo_servo1_max_deg,' ...
    'angulo_servo2_max_deg,velocidad_servo1_max_deg_s,velocidad_servo2_max_deg_s,' ...
    'estado_geometria,estado_actuadores,estado_sensor,estado_bola\n']);
if geometry_confirmed, geometry_status='IDENTIFICADA'; else, geometry_status='PROVISIONAL'; end
if actuator_confirmed, actuator_status='IDENTIFICADOS'; else, actuator_status='PROVISIONALES'; end
if camera_confirmed, camera_status='CALIBRADO'; else, camera_status='PROVISIONAL'; end
if ball_confirmed, ball_status='CONFIRMADA';
else, ball_status='PARAMETRICA_NO_CONFIRMADA'; end
for i=1:numel(results)
    m=results(i).metrics;
    fprintf(fid,'%s,%s,%.8g,%.8g,%.8g,%.8g,%.8g,%.8g,%.8g,%.8g,%.8g,%.8g,%.8g,%.8g,%.8g,%.8g,%.8g,%.8g,%s,%s,%s,%s\n',...
        scenario_label(results(i).scenario),results(i).controller, ...
        results(i).initial_m(1),results(i).initial_m(2),results(i).mass_kg, ...
        results(i).radius_m,results(i).delay_s,m.settling_time_s,m.overshoot_pct, ...
        m.steady_error_m,m.IAE_m_s,m.ISE_m2_s,m.RMS_error_m, ...
        m.max_platform_tilt_deg,m.max_servo1_angle_deg,m.max_servo2_angle_deg, ...
        m.max_servo1_rate_deg_s,m.max_servo2_rate_deg_s, ...
        geometry_status,actuator_status,camera_status,ball_status);
end
clear cleanup;
end

function label=scenario_label(s)
switch s
    case 'regulation', label='Regulación';
    case 'circle', label='Trayectoria circular';
    case 'push', label='Empujón paramétrico';
    otherwise, error('Escenario desconocido: %s',s);
end
end

function plot_results(results,outdir)
figure('visible','off','Name','MIL físico: posiciones');
scenarios={'regulation','circle','push'};
for i=1:3
    subplot(3,1,i);
    for c={'PID','LQR'}
        j=find(strcmp({results.scenario},scenarios{i}) & ...
            strcmp({results.controller},c{1}),1,'first');
        if ~isempty(j)
            plot(results(j).t,results(j).position_m(1,:), ...
                'DisplayName',[c{1} ' x']); hold on;
            plot(results(j).t,results(j).position_m(2,:), '--', ...
                'DisplayName',[c{1} ' y']);
        end
    end
    j=find(strcmp({results.scenario},scenarios{i}),1,'first');
    plot(results(j).t,results(j).reference_m(1,:),'k:', ...
        'DisplayName','Referencia x');
    plot(results(j).t,results(j).reference_m(2,:),'k-.', ...
        'DisplayName','Referencia y');
    grid on; ylabel('Posición [m]');
    if i==1, title('Regulación'); elseif i==2, title('Seguimiento circular');
    else, title('Empujón paramétrico'); end
    legend('Location','eastoutside');
end
xlabel('Tiempo [s]');
print(fullfile(outdir,'posiciones_mil_fisico.png'),'-dpng','-r120');
close(gcf);

figure('visible','off','Name','Inclinaciones y servos');
j=find(strcmp({results.scenario},'regulation') & ...
    strcmp({results.controller},'PID'),1,'first');
subplot(2,1,1);
plot(results(j).t,results(j).tilt_deg(1,:), ...
    results(j).t,results(j).tilt_deg(2,:));
grid on; ylabel('Inclinación del plato [°]');
legend('\alpha','\beta','Location','best');
subplot(2,1,2);
plot(results(j).t,results(j).servo_angle_deg(1,:), ...
    results(j).t,results(j).servo_angle_deg(2,:));
grid on; xlabel('Tiempo [s]'); ylabel('Ángulo servo [°]');
legend('Servo 1','Servo 2','Location','best');
print(fullfile(outdir,'inclinacion_y_servo_mil_fisico.png'),'-dpng','-r120');
close(gcf);
end

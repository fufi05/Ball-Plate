function mdl = crear_ball_plate()
% CREAR_BALL_PLATE Construye y guarda una comparacion Simulink de dos ejes.
% Uso: colocar este archivo en una carpeta escribible y ejecutar:
%   mdl = crear_ball_plate;
%   out = sim(mdl);
%   figure; plot(out.pos_x); grid on
%   legend('Lineal','No lineal'); ylabel('x [m]'); xlabel('t [s]');
%
% Requiere MATLAB + Simulink. No requiere Control System Toolbox ni Simscape.
% Genera ball_plate_comparacion.slx junto a este archivo; no sobrescribe.
% Cambiar los parametros de abajo ANTES de construir el modelo.
% Tras construirlo, tambien se pueden editar en su Model Workspace.
%
% Referencias: Lefrouni y Taibi (2024), ecuaciones (10)-(16), y resumen
% de modelado del proyecto, 17-10-2026. La dinamica del servo es un SUPUESTO
% adicional, no una identificacion del MG996R ni parte de esas ecuaciones.
% Modelo reducido por ejes: sin acoplamientos, terminos centrifugos,
% rozamiento ni deslizamiento. No representa aun los tres servos reales.
% Angulos: desviaciones en GRADOS respecto a la pose de plato horizontal.
% Posicion: metros. Velocidad angular: grados/s. Tiempo: segundos.

p.g = 9.81;
p.mb = 0.26;                  % kg: provisional
p.rb = 0.02;                  % m: provisional
p.Jb = 4.16e-5;               % kg*m^2: bola solida, 2/5*m*r^2
p.rM = 0.0245;                % m: geometria de referencia, no del Stewart
p.Lx = 0.134;                 % m: geometria de referencia
p.Ly = 0.168;                 % m: geometria de referencia
p.Ks = 1;                    % grado/grado: supuesto
p.taus = 0.1;                % s: provisional, por identificar
p.thmax = 30;                % grados: limite RELATIVO provisional
p.vmax = 400;                % grados/s: limite provisional
p.ux = 1;                    % escalon virtual en x [grados]
p.uy = 1;                    % escalon virtual en y [grados]

mdl = 'ball_plate_comparacion';
folder = fileparts(mfilename('fullpath'));
target = fullfile(folder,[mdl '.slx']);
if bdIsLoaded(mdl) || exist(target,'file') || ~isempty(which([mdl '.slx']))
    error('El modelo %s ya existe o esta abierto. Renombre o mueva la copia existente.',mdl);
end
load_system('simulink');
new_system(mdl);
w = get_param(mdl,'ModelWorkspace');
assignin(w,'p',p);
% Los derivados se recalculan desde los parametros fisicos en cada inicio.
% No usar clear ni clc en el InitFcn.
init = sprintf([...
    'bpw = get_param(bdroot,''ModelWorkspace'');\n' ...
    'evalin(bpw,''assert(p.taus>0 && p.mb>0 && p.rb>0 && p.Jb>=0 && p.Lx>0 && p.Ly>0 && p.thmax>0 && p.vmax>0);'');\n' ...
    'evalin(bpw,''c = p.mb*p.rb^2/(p.mb*p.rb^2+p.Jb);'');\n' ...
    'evalin(bpw,''Hx = p.g*c*p.rM/p.Lx; Hy = p.g*c*p.rM/p.Ly;'');\n' ...
    'evalin(bpw,''Kbx = Hx*pi/180; Kby = Hy*pi/180;'');\n' ...
    'clear bpw;']);
set_param(mdl,'InitFcn',init,'SolverType','Variable-step','Solver','ode45',...
    'StopTime','1','MaxStep','0.001','RelTol','1e-7','AbsTol','1e-9',...
    'ReturnWorkspaceOutputs','on');
% Inicializar tambien para poder actualizar/inspeccionar antes de simular.
evalin(w,'c = p.mb*p.rb^2/(p.mb*p.rb^2+p.Jb);');
evalin(w,'Hx = p.g*c*p.rM/p.Lx; Hy = p.g*c*p.rM/p.Ly;');
evalin(w,'Kbx = Hx*pi/180; Kby = Hy*pi/180;');

for k = 1:2
    axes_names = {'x','y'};
    ax = axes_names{k};
    y = 80+(k-1)*280;
    step = ['Comando_' ax '_deg'];
    lin = ['Lineal_' ax];
    nlin = ['No_lineal_' ax];
    mux = ['Comparar_' ax];
    scope = ['Scope_' ax '_m'];
    log = ['Registro_' ax];
    add_block('simulink/Sources/Step',[mdl '/' step],...
        'Time','0','Before','0','After',['p.u' ax],...
        'Position',[40 y+40 80 y+70]);
    make_linear([mdl '/' lin],ax,[150 y 300 y+60]);
    make_nonlinear([mdl '/' nlin],ax,[150 y+100 300 y+160]);
    add_block('simulink/Signal Routing/Mux',[mdl '/' mux],...
        'Inputs','2','Position',[370 y+35 375 y+125]);
    add_block('simulink/Sinks/Scope',[mdl '/' scope],...
        'Position',[465 y+20 505 y+60]);
    add_block('simulink/Sinks/To Workspace',[mdl '/' log],...
        'VariableName',['pos_' ax],'SaveFormat','Timeseries',...
        'MaxDataPoints','inf','Position',[440 y+100 550 y+135]);
    add_line(mdl,[step '/1'],[lin '/1'],'autorouting','on');
    add_line(mdl,[step '/1'],[nlin '/1'],'autorouting','on');
    add_line(mdl,[lin '/1'],[mux '/1'],'autorouting','on');
    add_line(mdl,[nlin '/1'],[mux '/2'],'autorouting','on');
    add_line(mdl,[mux '/1'],[scope '/1'],'autorouting','on');
    add_line(mdl,[mux '/1'],[log '/1'],'autorouting','on');
end
note = Simulink.Annotation(mdl,sprintf([...
    'PLANTA REDUCIDA: COMPARACION EN LAZO ABIERTO\n' ...
    'Entrada: grados relativos. Salida: metros. IC = 0.\n' ...
    'Mux: 1 = lineal, 2 = no lineal.\n' ...
    'Sin controlador, sensor IR ni cinematica de tres servos.']));
note.Position = [40 5];
save_system(mdl,target,'SaveModelWorkspace',true);
open_system(mdl);
fprintf('Modelo creado: %s\n',target);
fprintf('Kbx = %.8f; Kby = %.8f [m/s^2 por grado]\n',...
    evalin(w,'Kbx'),evalin(w,'Kby'));
fprintf('Ejecute: out = sim(''%s'');\n',mdl);
end

function make_linear(sys,ax,pos)
add_block('built-in/Subsystem',sys,'Position',pos);
add_block('simulink/Ports & Subsystems/In1',[sys '/u_deg'],...
    'Position',[25 80 55 100]);
add_block('simulink/Continuous/Transfer Fcn',[sys '/Servo'],...
    'Numerator','p.Ks','Denominator','[p.taus 1]',...
    'Position',[100 65 200 115]);
add_block('simulink/Math Operations/Gain',[sys '/Kb'],...
    'Gain',['Kb' ax],'Position',[245 70 315 110]);
add_block('simulink/Continuous/Integrator',[sys '/Velocidad'],...
    'InitialCondition','0','Position',[365 75 395 105]);
add_block('simulink/Continuous/Integrator',[sys '/Posicion'],...
    'InitialCondition','0','Position',[445 75 475 105]);
add_block('simulink/Ports & Subsystems/Out1',[sys '/pos_m'],...
    'Position',[530 80 560 100]);
chain = {'u_deg','Servo','Kb','Velocidad','Posicion','pos_m'};
for j = 1:numel(chain)-1
    add_line(sys,[chain{j} '/1'],[chain{j+1} '/1'],'autorouting','on');
end
end

function make_nonlinear(sys,ax,pos)
add_block('built-in/Subsystem',sys,'Position',pos);
add_block('simulink/Ports & Subsystems/In1',[sys '/u_deg'],...
    'Position',[20 80 50 100]);
add_block('simulink/Math Operations/Gain',[sys '/Ks'],...
    'Gain','p.Ks','Position',[75 70 115 110]);
add_block('simulink/Discontinuities/Saturation',[sys '/Limite_objetivo'],...
    'UpperLimit','p.thmax','LowerLimit','-p.thmax',...
    'Position',[155 70 205 110]);
add_block('simulink/Math Operations/Sum',[sys '/Error_servo'],...
    'Inputs','+-','Position',[245 75 265 105]);
add_block('simulink/Math Operations/Gain',[sys '/Uno_sobre_tau'],...
    'Gain','1/p.taus','Position',[305 70 365 110]);
add_block('simulink/Discontinuities/Saturation',[sys '/Limite_velocidad'],...
    'UpperLimit','p.vmax','LowerLimit','-p.vmax',...
    'Position',[405 70 465 110]);
add_block('simulink/Continuous/Integrator',[sys '/Theta_deg'],...
    'InitialCondition','0','LimitOutput','on',...
    'UpperSaturationLimit','p.thmax','LowerSaturationLimit','-p.thmax',...
    'Position',[510 75 540 105]);
add_block('simulink/Math Operations/Gain',[sys '/Grados_a_rad'],...
    'Gain','pi/180','Position',[595 70 655 110]);
add_block('simulink/Math Operations/Trigonometric Function',[sys '/sin'],...
    'Operator','sin','Position',[700 70 750 110]);
add_block('simulink/Math Operations/Gain',[sys '/H'],...
    'Gain',['H' ax],'Position',[795 70 855 110]);
add_block('simulink/Continuous/Integrator',[sys '/Velocidad'],...
    'InitialCondition','0','Position',[900 75 930 105]);
add_block('simulink/Continuous/Integrator',[sys '/Posicion'],...
    'InitialCondition','0','Position',[975 75 1005 105]);
add_block('simulink/Ports & Subsystems/Out1',[sys '/pos_m'],...
    'Position',[1050 80 1080 100]);
chain = {'u_deg','Ks','Limite_objetivo','Error_servo','Uno_sobre_tau',...
    'Limite_velocidad','Theta_deg','Grados_a_rad','sin','H',...
    'Velocidad','Posicion','pos_m'};
for j = 1:numel(chain)-1
    add_line(sys,[chain{j} '/1'],[chain{j+1} '/1'],'autorouting','on');
end
add_line(sys,'Theta_deg/1','Error_servo/2','autorouting','on');
end

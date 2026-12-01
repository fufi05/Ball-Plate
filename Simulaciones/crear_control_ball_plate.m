function mdl = crear_control_ball_plate()
% CREAR_CONTROL_BALL_PLATE Lazo cerrado de dos ejes para el ball & plate.
% Requiere que ball_plate_comparacion.slx (generado por crear_ball_plate.m)
% este en el path. Solo necesita Simulink (no Control System Toolbox).
% Genera ball_plate_control.slx junto a este archivo; no sobrescribe.
%
% Controlador por eje: PID 2-DOF (I-PD) con filtro derivativo y anti-windup.
% Diseno por colocacion de polos: 4 polos reales en s = -a, a = 1/(4*taus).
% Planta (grados -> m): Kb*Ks/(s^2 (taus s + 1)), Kb en m/s^2 por grado.

src = 'ball_plate_comparacion';
mdl = 'ball_plate_control';
folder = fileparts(mfilename('fullpath'));
target = fullfile(folder,[mdl '.slx']);
if bdIsLoaded(mdl) || exist(target,'file')
    error('El modelo %s ya existe o esta abierto. Renombre o mueva la copia existente.',mdl);
end
load_system(src);
p = get_param(src,'ModelWorkspace').getVariable('p');
p.rx = 0.05;                  % m: referencia escalon en x
p.ry = 0.05;                  % m: referencia escalon en y
p.N  = 100;                   % rad/s: filtro derivativo

% --- Ganancias de diseno (mismas formulas que el InitFcn de la planta) ---
c  = p.mb*p.rb^2/(p.mb*p.rb^2 + p.Jb);
Kb = [p.g*c*p.rM/p.Lx, p.g*c*p.rM/p.Ly]*pi/180*p.Ks;   % [x y]
a  = 1/(4*p.taus);
Kd = 6*a^2*p.taus./Kb;
Kp = 4*a^3*p.taus./Kb;
Ki = a^4*p.taus./Kb;

new_system(mdl);
w = get_param(mdl,'ModelWorkspace');
assignin(w,'p',p);
set_param(mdl,'InitFcn',get_param(src,'InitFcn'),'SolverType','Variable-step',...
    'Solver','ode45','StopTime','10','MaxStep','0.001','RelTol','1e-7',...
    'AbsTol','1e-9','ReturnWorkspaceOutputs','on');
evalin(w,'c = p.mb*p.rb^2/(p.mb*p.rb^2+p.Jb);');
evalin(w,'Hx = p.g*c*p.rM/p.Lx; Hy = p.g*c*p.rM/p.Ly;');
evalin(w,'Kbx = Hx*pi/180; Kby = Hy*pi/180;');
names = {'x','y'};
for k = 1:2
    ax = names{k};
    assignin(w,['Kp' ax],Kp(k));
    assignin(w,['Ki' ax],Ki(k));
    assignin(w,['Kd' ax],Kd(k));
    y = 80 + (k-1)*220;
    ref = ['Ref_' ax '_m']; pid = ['PID_' ax]; pl = ['Planta_' ax];
    sc = ['Scope_' ax]; lp = ['Reg_pos_' ax]; lu = ['Reg_u_' ax];
    add_block('simulink/Sources/Step',[mdl '/' ref],'Time','0.5','Before','0',...
        'After',['p.r' ax],'Position',[40 y 80 y+30]);
    add_block('simulink/Continuous/PID Controller (2DOF)',[mdl '/' pid],...
        'P',['Kp' ax],'I',['Ki' ax],'D',['Kd' ax],'N','p.N','b','0','c','0',...
        'LimitOutput','on','UpperSaturationLimit','p.thmax',...
        'LowerSaturationLimit','-p.thmax','AntiWindupMode','clamping',...
        'Position',[160 y 260 y+70]);
    add_block([src '/No_lineal_' ax],[mdl '/' pl],'Position',[340 y 440 y+60]);
    add_block('simulink/Sinks/Scope',[mdl '/' sc],'Position',[540 y 580 y+30]);
    add_block('simulink/Sinks/To Workspace',[mdl '/' lp],'VariableName',['pos_' ax],...
        'SaveFormat','Timeseries','MaxDataPoints','inf','Position',[540 y+50 640 y+80]);
    add_block('simulink/Sinks/To Workspace',[mdl '/' lu],'VariableName',['u_' ax],...
        'SaveFormat','Timeseries','MaxDataPoints','inf','Position',[300 y+100 400 y+130]);
    add_line(mdl,[ref '/1'],[pid '/1'],'autorouting','on');
    add_line(mdl,[pid '/1'],[pl '/1'],'autorouting','on');
    add_line(mdl,[pl '/1'],[pid '/2'],'autorouting','on');
    add_line(mdl,[pl '/1'],[sc '/1'],'autorouting','on');
    add_line(mdl,[pl '/1'],[lp '/1'],'autorouting','on');
    add_line(mdl,[pid '/1'],[lu '/1'],'autorouting','on');
end
save_system(mdl,target,'SaveModelWorkspace',true);
close_system(src,0);
open_system(mdl);
fprintf('Modelo creado: %s\n',target);
fprintf('x: Kp=%.1f Ki=%.1f Kd=%.1f [grados/m, /(m s), s*grados/m]\n',Kp(1),Ki(1),Kd(1));
fprintf('y: Kp=%.1f Ki=%.1f Kd=%.1f\n',Kp(2),Ki(2),Kd(2));
fprintf('Ejecute: out = sim(''%s''); plot(out.pos_x); hold on; plot(out.pos_y)\n',mdl);
end

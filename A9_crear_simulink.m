function A9_crear_simulink()
% Genera archivos SLX nativos en MATLAB/Simulink. No requiere editar bloques a mano.
% Controller es el SUT: deliberadamente sin Scope interno (la instrumentacion esta en los bancos).
base=fileparts(mfilename('fullpath')); addpath(base); old=pwd; cd(base); c=onCleanup(@()cd(old)); %#ok<NASGU>
P=bp_parametros(); Ts=num2str(P.Ts,17);
crearSUT(Ts);
for n={'BP_Modelos','BP_MIL','BP_Test_SIL'}
 name=n{1}; nuevo(name,Ts);
 if strcmp(name,'BP_Modelos')
  set_param(name,'StopTime','1.4'); P.x0=zeros(6,1);
  bloque(name,'Sources/Step','Entrada',[35 125 100 165],'Time','.2','Before','[0;0]','After',mat2str(P.M*[.08;-.05],17),'SampleTime',Ts);
  bloque(name,'Sources/Constant','Disturbio',[35 220 100 250],'Value','[0;0]','SampleTime',Ts);
  for k=1:2
   tag=sprintf('Modelo%d',k); b=planta(name,tag,200+230*(k-1),90,P,k==2);
   conectar(name,'Entrada/1',[b '/2']); conectar(name,'Disturbio/1',[b '/3']);
   ver(name,[tag '_estado'],[b '/1'],[650 60+230*(k-1) 710 100+230*(k-1)]);
  end
 else
  P=bp_parametros();
  bloque(name,'Sources/Constant','Referencia',[25 20 85 50],'Value','[0;0]','SampleTime',Ts);
  bloque(name,'Sources/Constant','Valida',[25 70 85 100],'Value','1','OutDataTypeStr','double','SampleTime',Ts);
  bloque(name,'Sources/Step','Pulso_inicio',[20 130 95 160],'Time','5','Before','[0;0]','After','[35;-20]','SampleTime',Ts);
  bloque(name,'Sources/Step','Pulso_fin',[20 180 95 210],'Time','5.1','Before','[0;0]','After','[-35;20]','SampleTime',Ts);
  bloque(name,'Math Operations/Sum','Perturbacion',[130 150 155 190],'Inputs','++');
  conectar(name,'Pulso_inicio/1','Perturbacion/1'); conectar(name,'Pulso_fin/1','Perturbacion/2');
  for k=1:2
   if k==1, tag='PID_Normal'; elseif strcmp(name,'BP_MIL'), tag='LQR'; else, tag='PID_SIL'; end
   y=240+250*(k-1); b=planta(name,tag,580,y,P,false);
   if strcmp(tag,'LQR')
    f=sprintf(['function [u,q]=f(x,r)\n%%#codegen\npersistent q0\nif isempty(q0), q0=zeros(2,1); end\n' ...
    'u=min(max(-%s*[x(1:2)-r;x(3:6)],-1),1);\nq=bp_actuador(u,[x(1:2)-r;x(3:4)],q0,%s); q0=q;\nend'],mat2str(P.K,17),Ts);
    mf(name,tag,[315 y 480 y+75],f); conectar(name,[b '/1'],[tag '/1']); conectar(name,'Referencia/1',[tag '/2']);
   else
    mf(name,[tag '_Medicion'],[205 y 280 y+45],sprintf('function z=f(x)\n%%#codegen\nz=x(1:4);\nend'));
    conectar(name,[b '/1'],[tag '_Medicion/1']);
    add_block('simulink/Ports & Subsystems/Model',[name '/' tag],'Position',[315 y 480 y+75],'ModelName','Controller');
    if strcmp(tag,'PID_SIL'), set_param([name '/' tag],'SimulationMode','Software-in-the-loop (SIL)'); end
    conectar(name,[tag '_Medicion/1'],[tag '/1']); conectar(name,'Referencia/1',[tag '/2']); conectar(name,'Valida/1',[tag '/3']);
   end
   conectar(name,[tag '/2'],[b '/2']); conectar(name,'Perturbacion/1',[b '/3']);
   ver(name,[tag '_estado'],[b '/1'],[825 y 885 y+40]);
   ver(name,[tag '_u'],[tag '/1'],[825 y+70 885 y+110]);
   ver(name,[tag '_q'],[tag '/2'],[825 y+140 885 y+180]);
  end
 end
 save_system(name,fullfile(base,[name '.slx']));
end
open_system('BP_MIL'); open_system('BP_MIL/Scope_PID_Normal_estado');
fprintf('SLX creados. Ejecute A10_ejecutar_simulink para simulacion y graficas.\n');
end
function crearSUT(Ts)
n='Controller'; nuevo(n,Ts);
set_param(n,'StopTime','inf');
for j=1:3
 nombres={'z','r','valid'}; dims={'4','2','1'};
 bloque(n,'Ports & Subsystems/In1',nombres{j},[35 40+70*j 65 54+70*j],'Port',num2str(j),'PortDimensions',dims{j},'OutDataTypeStr','double','SampleTime',Ts);
end
f=sprintf(['function [u,q]=f(z,r,valid)\n%%#codegen\npersistent s\nif isempty(s), s=zeros(6,1); end\n' ...
'[u,q,sn]=bp_pid_core(z,r,valid~=0,s,%s); s=sn;\nend'],Ts);
mf(n,'Algoritmo_PID',[160 100 340 245],f);
for j=1:3, nombres={'z','r','valid'}; conectar(n,[nombres{j} '/1'],sprintf('Algoritmo_PID/%d',j)); end
bloque(n,'Ports & Subsystems/Out1','u',[420 120 450 134],'Port','1');
bloque(n,'Ports & Subsystems/Out1','q',[420 205 450 219],'Port','2');
conectar(n,'Algoritmo_PID/1','u/1'); conectar(n,'Algoritmo_PID/2','q/1');
try, set_param(n,'SystemTargetFile','ert.tlc'); catch ME, warning('ERT no disponible: %s. SIL requiere licencia.',ME.message); end
set_param(n,'ModelReferenceNumInstancesAllowed','Multi');
set_param(n,'CodeInterfacePackaging','Reusable function');
save_system(n);
end
function name=planta(n,tag,x,y,P,linear)
% Subsystem con salida x = estado retardado, entrada 1 ficticia no requerida.
% Implementado con bloque MATLAB Function de tres entradas: estado, q y d.
% Puerto externo 1 es estado de salida; q y d se conectan a funcion /2 y /3.
name=[tag '_Memoria']; fcn=[tag '_Dinamica'];
Ts=num2str(P.Ts,17);
bloque(n,'Discrete/Unit Delay',name,[x+150 y x+205 y+55],'InitialCondition',mat2str(P.x0,17),'SampleTime',Ts);
f=sprintf('function xn=f(x,q,d)\n%%#codegen\nxn=bp_plant_step(x,q,d,%s,%.17g,%.17g,%.17g,%s,%d);\nend',Ts,P.tau,P.slope,P.drag,mat2str(P.H,17),linear);
mf(n,fcn,[x y x+110 y+85],f); conectar(n,[name '/1'],[fcn '/1']); conectar(n,[fcn '/1'],[name '/1']);
end
function nuevo(n,Ts)
if bdIsLoaded(n), close_system(n,0); end
if isfile([n '.slx']), copyfile([n '.slx'],[n '_' datestr(now,'yyyymmdd_HHMMSSFFF') '.slx.bak']); delete([n '.slx']); end
new_system(n); load_system(n);
set_param(n,'SolverType','Fixed-step','Solver','FixedStepDiscrete','FixedStep',Ts,'StopTime','20','ReturnWorkspaceOutputs','on');
end
function bloque(n,lib,b,pos,varargin)
add_block(['simulink/' lib],[n '/' b],'Position',pos,varargin{:});
end
function mf(n,b,pos,script)
bloque(n,'User-Defined Functions/MATLAB Function',b,pos);
c=find(sfroot,'-isa','Stateflow.EMChart','Path',[n '/' b]); c.Script=script;
end
function conectar(n,a,b)
% Resolver puerto de entrada a dinamica cuando la salida es la memoria.
if contains(b,'_Memoria/2') || contains(b,'_Memoria/3'), b=strrep(b,'_Memoria/','_Dinamica/'); end
add_line(n,a,b,'autorouting','on');
end
function ver(n,tag,src,pos)
bloque(n,'Sinks/Scope',['Scope_' tag],pos); conectar(n,src,['Scope_' tag '/1']);
pos=pos+[95 0 115 0]; bloque(n,'Sinks/To Workspace',['Log_' tag],pos,'VariableName',tag,'SaveFormat','Timeseries'); conectar(n,src,['Log_' tag '/1']);
end

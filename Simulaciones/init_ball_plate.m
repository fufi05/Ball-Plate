%% Parámetros (provisionales)
%% Parametros fisicos
p.g  = 9.81;        % gravedad [m/s^2]
p.mb = 0.26;        % masa de la bola [kg]
p.rb = 0.02;        % radio de la bola [m]
p.Jb = 4.16e-5;     % inercia de la bola [kg*m^2]

%% Geometria del mecanismo
% LX y LY quedan reservadas para las dimensiones fisicas del plato.
p.Lx = 0.134;       % longitud efectiva del plato en x [m]
p.Ly = p.Lx;       % longitud efectiva del plato en y [m]
p.rM = 0.0245;      % longitud del brazo del motor [m]

%% Modelo dinamico de los servomotores
% tau_x y tau_y son constantes de tiempo del modelo de primer orden, no
% retardos de transporte puros.
p.tau_x = 0.187;    % constante de tiempo del servo x [s]
p.tau_y = p.tau_x;  % constante de tiempo del servo y [s]
p.Ksx   = 1;   % ganancia estatica del servo x [deg/deg]
p.Ksy   = p.Ksx;    % ganancia estatica del servo y [deg/deg]


c  = (p.mb*(p.rb^2))/(p.mb*(p.rb^2)+p.Jb);               % 3/5 si la bola es hueca
vmax = 400;             % límite de velocidad del servo [°/s]
thmax = 30;             % saturación de recorrido [°]

p.Gx = p.g*c*(rM/Lx)*(pi/180);   % [m/s^2 por grado]
p.Gy = p.g*c*(rM/Ly)*(pi/180);   % [m/s^2 por grado]

%% Modelo lineal (entrada: grados, salida: metros)
A = [0 1 0; 0 0 Kb; 0 0 -1/taus];
B = [0; 0; Ks/taus];
C = [1 0 0];
G = ss(A,B,C,0);

pole(G), rank(ctrb(A,B)), rank(obsv(A,C))

%% Modelo no lineal
f = @(t,x,u) [ x(2);
    g*c*sin(asin((rM/L)*sind(x(3))));
    min(max((Ks*u - x(3))/taus,-vmax),vmax) ];

%% Comparación lineal vs no lineal (lazo abierto, escalón pequeño)
u0 = 1;                         % grados
t  = linspace(0,1,500);
[~,xn] = ode45(@(t,x) f(t,x,u0), t, [0;0;0]);
yl = lsim(G, u0*ones(size(t)), t);

figure; plot(t,yl*1e3,t,xn(:,1)*1e3,'--'); grid on
xlabel('t [s]'); ylabel('x [mm]'); legend('Lineal','No lineal')

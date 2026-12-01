%% Parametros de simulacion Ball & Plate
% Basado en el modelo de Khalid Lefrouni y Saoudi Taibi.
% Unidades SI: m, kg, s, grados.

clear; clc;

%% Parametros fisicos
p.g  = 9.81;        % gravedad [m/s^2]
p.mb = 0.26;        % masa de la bola [kg]
p.rb = 0.02;        % radio de la bola [m]
p.Jb = 4.16e-5;     % inercia de la bola [kg*m^2]

%% Geometria del mecanismo
p.Lx = 0.134;       % longitud efectiva del plato en x [m]
p.Ly = 0.168;       % longitud efectiva del plato en y [m]
p.rM = 0.0245;      % longitud del brazo del motor [m]

%% Retardos usados como referencia en el paper
p.tau_x = 0.1;      % retardo en x [s]
p.tau_y = p.tau_x;      % retardo en y [s]

%% Ganancia si la entrada es el angulo real del plato alpha/beta
p.K_plate = p.mb*p.g*p.rb^2/(p.mb*p.rb^2 + p.Jb);

%% Ganancias si la entrada es el angulo del motor theta_x/theta_y
p.Gx = p.K_plate*p.rM/p.Lx;
p.Gy = p.K_plate*p.rM/p.Ly;

%% Ganancia del servo
p.Ksx = 1;
p.Ksy = p.Ksx;

%% Modelo de espacio de estados: entrada = angulo de motor
% Estados: [x; xdot] [y; ydot]
% Entradas: [theta_x] [theta_y]
% Salidas: [x] [y]

Ax = [0 1; 
    0 0];

Bx = [0;
     p.Gx ];

Cx = [1 0];

Dx = 0;

sysX = ss(Ax,Bx,Cx,Dx);


Ay = [0 1; 
    0 0];

By = [0;
    p.Gy ];

Cy = [1 0];

Dy = 0;

sysY = ss(Ay,By,Cy,Dy);

%% Modelos por eje: entrada = angulo del motor, salida: posición de la bola
Gx_s = tf(p.Gx,[1 0 0]);
Gy_s = tf(p.Gy,[1 0 0]);
Gservo_x = tf(p.Ksx,[p.tau_x 1]);
Gservo_y = tf(p.Ksy, [p.tau_y 1]);

%% Modelos por eje: entrada = angulo real del plato
Gp_s = tf(p.K_plate,[1 0 0]);

%% Mostrar resumen
fprintf('K_plate = %.4f m/(s^2 rad)\n', p.K_plate);
fprintf('Gx      = %.4f m/(s^2 rad)\n', p.Gx);
fprintf('Gy      = %.4f m/(s^2 rad)\n', p.Gy);

 
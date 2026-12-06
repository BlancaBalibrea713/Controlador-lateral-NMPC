function p = parametros()
% Parametros del monoplaza y de los modulos, tal como en la P5.
%   Los ajustes propios del NMPC (horizonte, pesos...) no hacen falta
%   ponerlos aqui, controlLateral los añade solo con nmpc/parametrosNMPC.m.
p = struct();

p.m    = 230;      % masa [kg]
p.g    = 9.81;     % gravedad [m/s^2]
p.rho  = 1.225;    % densidad del aire [kg/m^3]
p.Cd   = 1.0;      % coef. aerodinamico
p.Af   = 1.1;      % area frontal [m^2]
p.fr   = 0.022;    % coef. de resistencia a la rodadura
p.Fx_drive_max = 2500;   % fuerza motriz maxima [N]
p.Fx_brake_max = 5000;   % fuerza de frenado maxima [N]
p.theta        = 0;      % inclinacion de la calzada [rad]

% adherencia por eje
p.mu_t = 1.5;
p.mu_d = 0.95*p.mu_t;

% dinamica lateral del vehiculo
p.ld  = 0.765;     % CG-eje delantero [m]
p.lt  = 0.765;     % CG-eje trasero [m]
p.Iz  = 130;       % inercia en guinada [kg m^2]
p.Cad = 35000;     % rigidez de deriva delantera [N/rad]
p.Cat = 50000;     % rigidez de deriva trasera [N/rad]

% control longitudinal (ACC, P3)
p.d0  = 6;         % distancia minima parado [m]
p.h   = 1.5;       % tiempo de cabecera [s]
p.Kv  = 1.5;       % ganancia modo velocidad [1/s]
p.Kg  = 0.4;       % ganancia modo distancia [1/s^2]
p.Kd  = 1.0;       % ganancia sobre velocidad relativa [1/s]
p.jerk_max = 30;   % limite de sobreaceleracion [m/s^3]

% control lateral
p.delta_max = 0.5; % giro maximo de la direccion [rad] (~29 grados)
p.Ld0 = 2.0;       % Pure Pursuit (solo para comparar): anticipacion base [m]
p.kLd = 0.3;       % Pure Pursuit (solo para comparar): anticipacion por velocidad [s]

% sensores
p.gps_sigma  = 0.5;    % ruido de posicion GPS [m]
p.acc_sigma  = 0.2;    % ruido del acelerometro [m/s^2]
p.gyro_sigma = 0.01;   % ruido del giroscopo [rad/s]
p.gps_cada   = 25;     % GPS a 20 Hz: 1 de cada 25 pasos
p.gps_corte  = [];     % [t_ini t_fin] de una perdida de GPS; [] = sin corte
p.gyro_bias  = 0;      % sesgo del giroscopo [rad/s]

% EKF: matrices de ruido
p.Q = diag([0.02, 0.02, 0.005, 0.10].^2);
p.R = diag([p.gps_sigma, p.gps_sigma].^2);

% frenado de emergencia (TTC)
p.ttc_umbral = 2.0;    % umbral de TTC [s]

% simulacion
p.v_set = 8;           % velocidad objetivo del ACC [m/s]
p.dt    = 0.002;       % paso de integracion [s]
end

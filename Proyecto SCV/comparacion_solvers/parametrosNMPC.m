function c = parametrosNMPC()
% Sintonia del controlador NMPC.
c.N  = 30;        % pasos del horizonte
c.Ts = 0.05;      % periodo del controlador [s] (horizonte 1.5 s)
c.sub = 3;        % subpasos RK4 por periodo
c.its = 2;        % iteraciones SQP por periodo
c.vmin = 3;       % velocidad minima en los angulos de deriva [m/s]
c.dFx_max = inf;  % sin limite de variacion de Fx en el NMPC
% pesos de los residuos
c.wn = 30; c.wnT = 60;   % error lateral (etapa, final)
c.wmu = 20;              % error de orientacion
c.wv = 6;                % error de velocidad
c.wr = 8;                % error de guinada respecto a v*kappa
c.wvy = 4;               % velocidad lateral
c.wc = 500;              % penalizacion por salir del corredor
c.wa = 150;              % penalizacion por exceso de deriva delantera
c.alim = deg2rad(8);     % deriva delantera a partir de la que penaliza
c.rd = 2; c.rdd = 300;   % angulo y variacion de direccion
c.rF = 2e-7; c.rdF = 3e-6; % fuerza y variacion de fuerza
c.margen = 0.10;         % margen a cada borde del corredor [m]
% Ajustes de diseno del controlador (no son datos del vehiculo):
c.ddelta_max = deg2rad(250); % velocidad maxima de giro que se permite pedir al volante [rad/s]
c.ancho_coche = 1.4;     % ancho que se reserva para el coche al calcular el corredor [m]
c.ancho_pista = 3;       % ancho del carril si p no trae p.ancho_pista (3 m, como en la P4/P5) [m]
% Agresividad por defecto del perfil de velocidad: fraccion de mu_d*g sobre
% la curvatura de la linea central. Elegida con margen respecto al limite
% encontrado en dos pistas distintas 
c.f = 1.10;
c.solver = 'propio';   % solo en esta copia: 'propio', 'quadprog' o 'ambos'
end

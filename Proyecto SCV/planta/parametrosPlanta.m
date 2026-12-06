function pl = parametrosPlanta()
% Datos propios de la planta de 4 ruedas (7DOF).
%   La planta del curso no los necesita (es una bicicleta), asi que no
%   vienen en las practicas: son hipotesis de este modelo, con valores
%   tipicos de un Formula Student electrico. El resto de datos del vehiculo
%   (masa, inercia, batalla, adherencias, rigideces) salen de p.
%   Para usar otros valores, pasar este struct modificado en p.planta.
pl.h_cg = 0.28;            % altura del centro de gravedad [m]
pl.tf   = 1.22;            % ancho de via delantero [m]
pl.tr   = 1.18;            % ancho de via trasero [m]
pl.Rw   = 0.23;            % radio de la rueda [m] (llanta de 10 pulgadas)
pl.Iw   = 0.30;            % inercia de rueda + transmision [kg m^2]
pl.reparto_traccion = 1.0; % fraccion de par motor al eje trasero (1 = traccion trasera, como en la P1)
pl.reparto_freno    = 0.6; % fraccion de frenada en el eje delantero
pl.reparto_balanceo = 0.5; % fraccion de la transferencia lateral que va al eje delantero
% neumatico (formula magica de Pacejka)
pl.C = 1.4;                % factor de forma (tipico de fuerza lateral)
pl.E = 0.0;                % factor de curvatura
pl.k_carga = -0.1;         % sensibilidad del agarre a la carga (por unidad de carga nominal)
pl.control_traccion = true;  % control de traccion y ABS (sin el, la rueda trasera patina con 2500 N)
% integracion
pl.n_sub = 10;             % subpasos por paso de la simulacion
pl.vmin  = 2;              % velocidad minima en los deslizamientos [m/s]
end

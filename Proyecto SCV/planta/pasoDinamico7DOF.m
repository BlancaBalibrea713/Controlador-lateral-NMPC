function z_next = pasoDinamico7DOF(z, u, p, dt)
% Planta de 4 ruedas (7 grados de libertad), mas realista
%   que la bicicleta del curso. Misma firma que pasoDinamico.
%
%   z = [X; Y; psi; vx; vy; r; w_FL; w_FR; w_RL; w_RR]
%       los 6 primeros son los mismos que en pasoDinamico; los 4 ultimos
%       son las velocidades de giro de las ruedas [rad/s]. Si llega un
%       estado de 6 valores (como el z0 de las practicas), las ruedas se
%       inicializan rodando sin deslizar.
%   u = [Fx; delta]: fuerza longitudinal pedida [N] y giro de las ruedas
%       delanteras [rad], como en pasoDinamico.
%
%   Grados de libertad: avance, deriva lateral, guinada y el giro de las
%   cuatro ruedas. Incluye:
%     * neumatico no lineal (formula magica de Pacejka) con deslizamiento
%       combinado: frenar o acelerar reduce la fuerza lateral disponible;
%     * transferencia de carga longitudinal y lateral, con sensibilidad
%       del neumatico a la carga;
%     * control de traccion y ABS ideales (se pueden desactivar).
%
%   Los datos del vehiculo salen de p (los de las practicas). Los datos
%   propios de este modelo estan en parametrosPlanta.m (o en p.planta).
%   Solo se usa para estudiar el controlador con un coche mas realista; la
%   competicion se simula con pasoDinamico.
if isfield(p, 'planta'), pl = p.planta; else, pl = parametrosPlanta(); end
z = z(:);
if numel(z) < 10
    z = [z(1:6); max(z(4), 0)/pl.Rw*ones(4,1)];
end
Fx = u(1);  delta = u(2);

% par en cada rueda [FL FR RL RR]: traccion segun reparto, frenada segun reparto
if Fx >= 0
    rep = [(1-pl.reparto_traccion)/2*[1 1], pl.reparto_traccion/2*[1 1]];
else
    rep = [pl.reparto_freno/2*[1 1], (1-pl.reparto_freno)/2*[1 1]];
end
T = Fx*pl.Rw*rep;

% integracion con subpasos (la dinamica de las ruedas es muy rapida)
h = dt/pl.n_sub;
for i = 1:pl.n_sub
    z = z + h*derivadas(z, T, delta, Fx, p, pl);
    z(4) = max(z(4), 0);          % sin marcha atras, como pasoDinamico
    z(7:10) = max(z(7:10), 0);    % las ruedas no giran hacia atras
end
z_next = z;
end

function dz = derivadas(z, T, delta, Fx, p, pl)
psi = z(3);  vx = z(4);  vy = z(5);  r = z(6);  w = z(7:10).';
L = p.ld + p.lt;
xs = [p.ld, p.ld, -p.lt, -p.lt];                  % posicion de cada rueda respecto al CG
ys = [pl.tf/2, -pl.tf/2, pl.tr/2, -pl.tr/2];      % izquierda positiva
dl = [delta, delta, 0, 0];                        % solo giran las delanteras

% cargas verticales con transferencia de carga (aceleraciones aproximadas)
Fz_eje = p.m*p.g*[p.lt, p.ld]/L;
Fxg = p.mu_d*Fz_eje(1) + p.mu_t*Fz_eje(2);
ax = max(min(Fx, Fxg), -Fxg)/p.m;
ay = vx*r;
Fz = cargasRuedas(p, pl, ax, ay);

% velocidades de cada rueda en sus ejes y deslizamientos
vxi = vx - r*ys;   vyi = vy + r*xs;
vxw =  vxi.*cos(dl) + vyi.*sin(dl);
vyw = -vxi.*sin(dl) + vyi.*cos(dl);
den = max(abs(vxw), pl.vmin);
kappa = (w*pl.Rw - vxw)./den;                     % deslizamiento longitudinal
alpha = -atan(vyw./den);                          % angulo de deriva (mismo signo que la P2)

% neumatico: el mismo agarre y la misma rigidez de deriva que la planta del curso
mu  = [p.mu_d, p.mu_d, p.mu_t, p.mu_t];
Fz0 = [Fz_eje(1)/2, Fz_eje(1)/2, Fz_eje(2)/2, Fz_eje(2)/2];
Ca  = [p.Cad/2, p.Cad/2, p.Cat/2, p.Cat/2];       % rigidez de deriva por rueda
[Fxw, Fyw] = neumaticoPacejka(kappa, alpha, Fz, Fz0, mu, Ca, pl);

% fuerzas en ejes del chasis
Fxb = Fxw.*cos(dl) - Fyw.*sin(dl);
Fyb = Fxw.*sin(dl) + Fyw.*cos(dl);
Ra = 0.5*p.rho*p.Cd*p.Af*vx^2;
Rr = p.fr*p.m*p.g*cos(p.theta);
Rg = p.m*p.g*sin(p.theta);

dvx = (sum(Fxb) - Ra - sign(vx)*Rr - Rg)/p.m + vy*r;
dvy = sum(Fyb)/p.m - vx*r;
dr  = sum(xs.*Fyb - ys.*Fxb)/p.Iz;
% control de traccion y ABS ideales: si una rueda pasa del deslizamiento
% de maxima fuerza, el par se limita al que transmite el neumatico
if pl.control_traccion
    kp = tan(pi/(2*pl.C))./(Ca./(pl.C*mu.*Fz0));   % deslizamiento del pico de Pacejka
    Tn = Fxw*pl.Rw;
    lim = (kappa > kp & T > Tn) | (kappa < -kp & T < Tn);
    T(lim) = Tn(lim);
end
dw  = (T - Fxw*pl.Rw)/pl.Iw;
dz = [vx*cos(psi) - vy*sin(psi); vx*sin(psi) + vy*cos(psi); r; dvx; dvy; dr; dw.'];
end

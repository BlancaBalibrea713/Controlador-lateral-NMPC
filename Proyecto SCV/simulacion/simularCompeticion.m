function h = simularCompeticion(z0, puntos, R, p, opc)
%SIMULARCOMPETICION Bucle completo de la P5 con todos los bloques del esquema.
%   Orden en cada paso (igual que la P5):
%     sensores -> estimadorEstado -> controlLongitudinal -> controlLateral
%     -> frenadoEmergencia -> pasoDinamico
%
%   z0      estado inicial [X; Y; psi; vx; vy; r]
%   puntos  lista [x y] de la linea central (lo que recibe controlLateral)
%   R       la misma pista preparada (pistasSCV), solo para las metricas
%   p       parametros (parametros.m)
%   opc     opciones:
%     .lateral  'nmpc' (controlLateral) o 'pp' (Pure Pursuit de la P4)
%     .modoFx   quien decide la fuerza:
%               'nmpc'    la fuerza del NMPC (Fx = mem_lat.Fx)
%               'fx_ext'  la del controlLongitudinal, y se le comunica al
%                         NMPC (mem_lat.Fx_ext = Fx) para que solo gire
%               'esquema' la del controlLongitudinal, sin comunicarla
%     .vset     @(t, est) velocidad objetivo del ACC (por defecto p.v_set)
%     .lider    struct con X0 y v (@(t) velocidad del lider), o vacio
%     .obst     obstaculo (struct X, Y) para la frenada de emergencia
%     .Tmax     tiempo maximo [s]
%     .parar    @(z, sAcum, t, stop) condicion de fin
%     .semilla  semilla del ruido de los sensores
%     .pCtrl    parametros que recibe el controlador lateral (por defecto p)
%     .estado   'ekf' (sensores + estimadorEstado, por defecto) o 'real'
%               (los controladores reciben el estado verdadero, como en la P4)
%     .planta   planta con la que se simula: @pasoDinamico (la del curso,
%               por defecto) o @pasoDinamico7DOF (carpeta planta, solo para
%               comparar con un coche mas realista)
% Carpetas del proyecto en el path (por si se ejecuta una seccion suelta
% o desde otra carpeta)
raiz_ = fileparts(fileparts(mfilename('fullpath')));
if ~exist('crearRuta', 'file') || ~exist('pasoDinamico7DOF', 'file'), addpath(raiz_, fullfile(raiz_, 'nmpc'), fullfile(raiz_, 'planta')); end
if ~isfield(opc,'lateral'),  opc.lateral = 'nmpc'; end
if ~isfield(opc,'modoFx'),   opc.modoFx = 'nmpc'; end
if ~isfield(opc,'vset'),     opc.vset = @(t, est) p.v_set; end
if ~isfield(opc,'lider'),    opc.lider = []; end
if ~isfield(opc,'obst'),     opc.obst = struct('X', 1e9, 'Y', 1e9); end
if ~isfield(opc,'parar'),    opc.parar = @(z, s, t, stop) false; end
if ~isfield(opc,'semilla'),  opc.semilla = 1; end
if ~isfield(opc,'pCtrl'),    opc.pCtrl = p; end
if ~isfield(opc,'estado'),   opc.estado = 'ekf'; end
if ~isfield(opc,'planta'),   opc.planta = @pasoDinamico; end
rng(opc.semilla);
dt = p.dt;  Nmax = round(opc.Tmax/dt);

% memorias de cada modulo (como en la P5)
z = z0(:);  u = [0; 0];
mem_e.xh = z(1:4);  mem_e.P = diag([1 1 0.2 1]);   % EKF
mem_l.Fx_prev = 0;                                  % longitudinal
mem_a = struct();                                   % lateral
mem_s.latched = false;                              % emergencia
if ~isempty(opc.lider), Xl = opc.lider.X0; else, Xl = NaN; end

dec = 10;  n = ceil(Nmax/dec) + 1;  L = nan(n, 12);  j = 0;
sAcum = [];  q_prev = [];  s_fr = [];  stop = false;  t = 0;
for k = 1:Nmax
    t = (k-1)*dt;
    % (1) sensores y (2) estimador
    med = sensores(z, u, p, k);
    [est, mem_e] = estimadorEstado(med, u, p, mem_e, dt);
    if strcmp(opc.estado, 'real')
        est = struct('X', z(1), 'Y', z(2), 'psi', z(3), 'vx', z(4), 'vy', z(5), 'r', z(6));
    end
    % (3) longitudinal: ACC de la P3
    if ~isempty(opc.lider)
        Vl = opc.lider.v(t);  Xl = Xl + Vl*dt;
        ref = struct('v_set', opc.vset(t, est), 'lead_X', Xl, 'lead_vx', Vl);
    else
        vs = opc.vset(t, est);
        ref = struct('v_set', vs, 'lead_X', est.X + 1e6, 'lead_vx', vs);
    end
    [Fx, mem_l] = controlLongitudinal(est, ref, p, mem_l);
    % (4) lateral
    if strcmp(opc.lateral, 'nmpc')
        if strcmp(opc.modoFx, 'fx_ext'), mem_a.Fx_ext = Fx; end
        [delta, mem_a] = controlLateral(est, puntos, opc.pCtrl, mem_a);
        if strcmp(opc.modoFx, 'nmpc'), Fx = mem_a.Fx; end
    else
        [delta, mem_a] = controlLateralPP(est, puntos, p, mem_a);
    end
    % (5) emergencia
    [stop, mem_s] = frenadoEmergencia(est, opc.obst, p, mem_s);
    if stop, Fx = -p.Fx_brake_max; end
    % (6) planta
    u = [Fx; delta];
    z = opc.planta(z, u, p, dt);

    % metricas con el estado VERDADERO
    [q, nn] = rutaFrenet(R, z(1), z(2), z(3), s_fr);  s_fr = q;
    if isempty(sAcum)
        sAcum = q;  if R.cerrada && q > R.L/2, sAcum = q - R.L; end
    else
        dq = q - q_prev;
        if R.cerrada
            if dq < -R.L/2, dq = dq + R.L; end
            if dq >  R.L/2, dq = dq - R.L; end
        end
        sAcum = sAcum + dq;
    end
    q_prev = q;
    fin = opc.parar(z, sAcum, t, stop);
    if mod(k-1, dec) == 0 || fin
        j = j + 1;
        L(j,:) = [t, sAcum, nn, z(1), z(2), z(4), delta, Fx, est.X, est.Y, ...
                  Xl - z(1), hypot(z(1)-opc.obst.X, z(2)-opc.obst.Y)];
    end
    if fin || abs(nn) > 15, break; end
end
L = L(1:j,:);
h.t = L(:,1);  h.s = L(:,2);  h.n = L(:,3);  h.X = L(:,4);  h.Y = L(:,5);
h.vx = L(:,6);  h.delta = L(:,7);  h.Fx = L(:,8);  h.Xh = L(:,9);  h.Yh = L(:,10);
h.gap = L(:,11);  h.d_obs = L(:,12);
h.fin = fin;  h.stop = stop;  h.zf = z;
h.hueco = R.ancho/2 - 1.4/2;              % metrica: coche de 1,4 m de ancho en el carril
h.sale = any(abs(h.n) > h.hueco);         % el lateral del coche pasa el borde
h.sale_cg = any(abs(h.n) > R.ancho/2);    % el centro de gravedad sale del carril (criterio de la P2/P5)
h.err_est = hypot(h.X - h.Xh, h.Y - h.Yh);
if isfield(mem_a, 'tCalc'), h.tCalc = mem_a.tCalc; else, h.tCalc = []; end
end

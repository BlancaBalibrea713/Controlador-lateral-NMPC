function [delta, mem] = controlLateral(est, path, p, mem)
% Control lateral NMPC con la interfaz de la P4/P5.
%   Sustituye al Pure Pursuit de la P4. Sus subfunciones estan en nmpc/.
%   [delta, mem] = controlLateral(est, path, p, mem)
%
%   est  estado estimado: est.X, est.Y, est.psi, est.vx, est.vy, est.r
%   path lista de puntos [x y] de la linea central (como en la P4), o una
%        ruta ya preparada con crearRuta + fijarReferencia
%   p    parametros del vehiculo (los de las practicas o los del profesor);
%        los ajustes del controlador se anaden de parametrosNMPC
%   mem  memoria del controlador (empezar con struct())
%
%   Se llama en cada paso de la planta y solo resuelve el NMPC cada
%   p.nmpc.Ts, como una ECU. El NMPC calcula tambien la fuerza
%   longitudinal, que queda en mem.Fx. Dos modos de uso:
%     * Completo: aplicar Fx = mem.Fx en la planta.
%     * Solo direccion: antes de llamar, poner mem.Fx_ext = Fx (la fuerza
%       que decide otro controlador, p. ej. el ACC); el NMPC la tiene en
%       cuenta en la prediccion y optimiza solo la direccion.
if ~isfield(mem,'U')
    % Las subfunciones del NMPC estan en la carpeta nmpc, junto a este archivo
    if ~exist('nmpcResolver', 'file')
        addpath(fullfile(fileparts(mfilename('fullpath')), 'nmpc'));
    end
    p = completarParametros(p);
    mem.p = p;
    mem.U = zeros(2, p.nmpc.N);  mem.up = [0;0];  mem.cuenta = 0;  mem.s = [];
    mem.sAcum = [];  mem.tCalc = [];  mem.rechazos = 0;  mem.qpFallos = 0;  mem.iters = 0;
    mem.Fx = 0;  mem.delta = 0;
    if isnumeric(path)
        mem.ruta = rutaDesdePuntos(path, p, est.vx);
    end
end
p = mem.p;  c = p.nmpc;
if isfield(mem,'ruta'), path = mem.ruta; end
paso = round(c.Ts/p.dt);
if mod(mem.cuenta, paso) == 0
    [s, n, mu] = rutaFrenet(path, est.X, est.Y, est.psi, mem.s);
    if isempty(mem.sAcum)
        mem.sAcum = s;
        if path.cerrada && s > path.L/2, mem.sAcum = s - path.L; end
    else
        ds = s - mem.s;
        if path.cerrada
            if ds < -path.L/2, ds = ds + path.L; end
            if ds >  path.L/2, ds = ds - path.L; end
        end
        mem.sAcum = mem.sAcum + ds;
    end
    mem.s = s;
    if isfield(path,'vuelta2') && mem.sAcum > path.L      % referencia distinta tras la 1a vuelta
        path.nref = path.vuelta2.nref;  path.vref = path.vuelta2.vref;  path.mref = path.vuelta2.mref;
    end
    Fx_libre = ~isfield(mem,'Fx_ext');
    U = [mem.U(:,2:end), mem.U(:,end)];
    if ~Fx_libre, U(2,:) = mem.Fx_ext; end
    x0 = [s; n; mu; est.vx; est.vy; est.r];
    t0 = tic;
    [U, info] = nmpcResolver(x0, U, mem.up, path, p.nmpc_modelo, c, Fx_libre);
    mem.tCalc(end+1) = toc(t0);
    mem.rechazos = mem.rechazos + info.rechazos;
    mem.qpFallos = mem.qpFallos + info.qp_fallos;
    mem.iters = mem.iters + info.iters;
    mem.U = U;  mem.up = U(:,1);  mem.delta = U(1,1);  mem.Fx = U(2,1);
end
mem.cuenta = mem.cuenta + 1;
delta = mem.delta;
end

function R = rutaDesdePuntos(P, p, v0)
% Convierte la lista de puntos [x y] en una ruta con perfil de velocidad.
P = P(:,1:2);
seg = hypot(diff(P(:,1)), diff(P(:,2)));
cierre = hypot(P(1,1)-P(end,1), P(1,2)-P(end,2));
cerrada = cierre < 5*median(seg);
if cerrada && cierre < 1e-6, P = P(1:end-1,:); end
if isfield(p, 'ancho_pista'), ancho = p.ancho_pista; else, ancho = p.nmpc.ancho_pista; end
R = crearRuta(P, cerrada, ancho);
opc = struct();
if ~cerrada, opc.v0 = max(v0, 0.5); end
R = fijarReferencia(R, 0*R.s, perfilVelocidad(R, R.kappa, p, p.nmpc.f, opc));
end

function v = perfilVelocidad(R, kappa, p, f, opc)
% Velocidad maxima con pasada adelante-atras y elipse de friccion.
%   f   = fraccion de la adherencia utilizada (0-1)
%   opc = struct con v0, vfin y vcap (opcionales)
if nargin < 5, opc = struct(); end
if ~isfield(opc,'vcap'), opc.vcap = 99; end
k = abs(kappa(:));
ay_max = min(p.mu_d, p.mu_t)*p.g*f; % Aceleración lateral máxima
L = p.ld + p.lt; 
%La fuerza longitudinal máxima que permiten los neumáticos.
Fx_grip = (p.mu_d*p.lt + p.mu_t*p.ld)/L*p.m*p.g*f; 
v = min(sqrt(ay_max./max(k,1e-4)), opc.vcap);% Velocidad límite en cada curva
n = numel(v);  ds = R.ds;
if ~R.cerrada && isfield(opc,'v0'),   v(1)   = max(opc.v0, 0.5); end
if ~R.cerrada && isfield(opc,'vfin'), v(end) = opc.vfin; end
pasadas = 1;  if R.cerrada, pasadas = 3; end
% Pasada hacia delante (límite de aceleración)
for j = 1:pasadas
    for i = 1:n-1
        a = acelMax(v(i), v(i)^2*k(i), 1);
        v(i+1) = min(v(i+1), sqrt(v(i)^2 + 2*a*ds));
    end
    if R.cerrada, v(1) = min(v(1), v(end)); end
end
%Pasada hacia atrás (límite de frenada)
for j = 1:pasadas
    for i = n-1:-1:1
        a = acelMax(v(i+1), v(i+1)^2*k(i+1), -1);
        v(i) = min(v(i), sqrt(v(i+1)^2 + 2*a*ds));
    end
    if R.cerrada, v(end) = min(v(end), v(1)); end
end
    function a = acelMax(vv, ay, signo)
        el = sqrt(max(0, 1 - (ay/ay_max)^2));
        Res = 0.5*p.rho*p.Cd*p.Af*vv^2 + p.fr*p.m*p.g;
        if signo > 0 % Si acelera, se restan las fuerzas resistentes
            a = max(0, el*min(p.Fx_drive_max, Fx_grip) - Res)/p.m;
        else % Si decelera, se suman las fuerzas resistentes
            a = (el*min(p.Fx_brake_max, Fx_grip) + Res)/p.m;
        end
    end
end

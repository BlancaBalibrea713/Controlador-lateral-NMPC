function [delta, mem] = controlLateralPP(est, path, p, mem)
%Pure Pursuit de la P4 
%   Es el controlLateral original de la practica 4. Se renombra para poder
%   compararlo con el NMPC sin que choquen los nombres. Solo se usa en las
%   pruebas de comparacion.
    if ~isfield(mem, 'idx'), mem.idx = 1; end
    x = est.X;  y = est.Y;  psi = est.psi;  vx = est.vx;
    L  = p.ld + p.lt;
    Ld = p.Ld0 + p.kLd*max(vx,0);
    [tx, ty, mem.idx] = buscarPuntoAdelante(path, x, y, Ld, mem.idx);
    alpha = atan2(ty - y, tx - x) - psi;
    alpha = atan2(sin(alpha), cos(alpha));
    delta = atan2(2*L*sin(alpha), Ld);
    delta = max(min(delta, p.delta_max), -p.delta_max);
end

function [tx, ty, idx] = buscarPuntoAdelante(path, x, y, Ld, idx)
    N = size(path,1);
    d2 = (path(:,1)-x).^2 + (path(:,2)-y).^2;
    [~, icerca] = min(d2);
    idx = icerca;
    for step = 0:N
        j = mod(idx-1+step, N) + 1;
        if hypot(path(j,1)-x, path(j,2)-y) >= Ld
            tx = path(j,1);  ty = path(j,2);  idx = j;  return;
        end
    end
    j = mod(idx-1+round(N/10), N) + 1;
    tx = path(j,1);  ty = path(j,2);  idx = j;
end

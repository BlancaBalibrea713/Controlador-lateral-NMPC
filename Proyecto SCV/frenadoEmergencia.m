function [stop, mem] = frenadoEmergencia(est, obst, p, mem)
    dx = obst.X - est.X;
    dy = obst.Y - est.Y;
    rango = hypot(dx,dy);

    delante = (cos(est.psi)*dx + sin(est.psi)*dy) > 0;

    v_cierre = est.vx;

    if delante && v_cierre >0.1
        ttc = rango/v_cierre;
    else
        ttc = inf;
    end

    disparo = delante && (ttc < p.ttc_umbral);
    mem.latched = mem.latched || disparo;
    stop = mem.latched;
end

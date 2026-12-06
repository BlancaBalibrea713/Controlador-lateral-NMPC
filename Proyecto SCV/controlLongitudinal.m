function [Fx, mem] = controlLongitudinal(est, ref, p, mem)
    vx = est.vx;

    d_des = p.d0 + p.h*vx;
    e_gap = (ref.lead_X - est.X) - d_des;

    a_vel = p.Kv*(ref.v_set - vx);
    a_gap = p.Kg*e_gap + p.Kd*(ref.lead_vx - vx);

    a_des = min(a_vel, a_gap);

    Faero = 0.5*p.rho*p.Cd*p.Af*vx^2;
    Frod  = p.fr*p.m*p.g;

    Fx = p.m*a_des + Faero + sign(vx)*Frod;

    Fx = min(max(Fx, -p.Fx_brake_max), p.Fx_drive_max);

    dFx = p.jerk_max*p.m*p.dt;
    Fx  = mem.Fx_prev + max(min(Fx - mem.Fx_prev, dFx), -dFx);
    mem.Fx_prev = Fx;
end

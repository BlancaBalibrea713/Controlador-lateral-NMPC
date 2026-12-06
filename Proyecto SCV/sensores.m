function med = sensores(z, u, p, k)
    vx=z(4); vy=z(5); r=z(6); Fx=u(1);

    Fx_max = (p.mu_d*p.lt + p.mu_t*p.ld)*p.m*p.g/(p.ld + p.lt);
    Fx = max(min(Fx, Fx_max), -Fx_max);

    Faero=0.5*p.rho*p.Cd*p.Af*vx^2; Frod=p.fr*p.m*p.g*cos(p.theta);
    Fpend=p.m*p.g*sin(p.theta);

    ax_true = (Fx - Faero - sign(vx)*Frod - Fpend)/p.m + vy*r;

    med.acc  = ax_true + p.acc_sigma*randn;
    med.gyro = r + p.gyro_bias + p.gyro_sigma*randn;

    t = (k-1)*p.dt;
    en_corte = ~isempty(p.gps_corte) && t >= p.gps_corte(1) && t <= p.gps_corte(2);
    med.hay_gps = (mod(k-1, p.gps_cada) == 0) && ~en_corte;
    if med.hay_gps
        med.gps_X = z(1) + p.gps_sigma*randn;
        med.gps_Y = z(2) + p.gps_sigma*randn;
    else
        med.gps_X = NaN;  med.gps_Y = NaN;
    end
end

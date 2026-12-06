function z_next = pasoDinamico(z, u, p, dt)
    Fx = u(1);
    delta = u(2);
    X = z(1); Y =z(2); psi = z(3);
    vx = z(4); vy = z(5); r = z(6);
    L = p.ld + p.lt;
    vx_c = max(vx, 1.0);

    alpha_d = delta - (vy + p.ld*r)/vx_c;
    alpha_t = - (vy - p.lt*r)/vx_c;
    Fyd = p.Cad*alpha_d;
    Fyt = p.Cat*alpha_t;

    Fzd = p.m*p.g*p.lt/L;
    Fzt = p.m*p.g*p.ld/L;
    Fyd = max(min(Fyd, p.mu_d*Fzd), -p.mu_d*Fzd);
    Fyt = max(min(Fyt, p.mu_t*Fzt), -p.mu_t*Fzt);
    Fx_max = p.mu_d*Fzd + p.mu_t*Fzt;
    Fx = max(min(Fx, Fx_max), - Fx_max);

    Ra = 0.5*p.rho*p.Cd*p.Af*vx^2;
    Rr  = p.fr*p.m*p.g*cos(p.theta);
    Rg = p.m*p.g*sin(p.theta);

    ax_l    = (Fx - Ra - sign(vx)*Rr- Rg) / p.m;
    ax = ax_l + vy*r;
    ay = (Fyd + Fyt)/p.m - vx*r;
    dr  = (p.ld*Fyd - p.lt*Fyt)/p.Iz;

    vx_next  = max(vx + ax*dt, 0);
    vy_next  = vy + ay*dt;
    r_next   = r  + dr*dt;
    X_next   = X + (vx*cos(psi) - vy*sin(psi))*dt;
    Y_next   = Y + (vx*sin(psi) + vy*cos(psi))*dt;
    psi_next = psi + r*dt;
    z_next = [X_next; Y_next; psi_next; vx_next; vy_next; r_next];
end

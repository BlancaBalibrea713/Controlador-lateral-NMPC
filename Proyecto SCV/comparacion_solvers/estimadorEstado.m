function [est, mem] = estimadorEstado(med, u, p, mem, dt)

    xh = mem.xh;
    P = mem.P;
    X = xh(1); Y = xh(2); psi = xh(3); vx = xh(4);

    r_med = med.gyro;
    ax_med = med.acc;
    xh_pred = [X + vx*cos(psi)*dt;
               Y + vx*sin(psi)*dt;
               psi + r_med*dt;
               vx + ax_med*dt];

    F = [1, 0, -vx*sin(psi)*dt, cos(psi)*dt;
         0, 1, vx*cos(psi)*dt, sin(psi)*dt;
         0, 0, 1, 0;
         0, 0, 0, 1];
    P_pred = F*P*F.' + p.Q;

    if med.hay_gps
        z = [med.gps_X; med.gps_Y];

        H = [1 0 0 0; 0 1 0 0];
        y = z - H*xh_pred;
        S = H*P_pred*H.' + p.R;
        K = P_pred*H.'/S;
        xh = xh_pred + K*y;
        P = (eye(4)-K*H)*P_pred;
    else
        xh = xh_pred; P=P_pred;
    end

    mem.xh = xh; mem.P = P;

    est.X = xh(1);
    est.Y = xh(2);
    est.psi = xh(3);
    est.vx = xh(4);
    est.vy = 0;
    est.r = med.gyro;
end

function dx = nmpcDinamica(x, u, R, p, c)
% Modelo de prediccion en coordenadas de Frenet (vectorizado).
%   x = [s; n; mu; vx; vy; r] por columnas, u = [delta; Fx] por columnas.
s = x(1,:); n = x(2,:); mu = x(3,:); vx = x(4,:); vy = x(5,:); r = x(6,:);
d = u(1,:); Fx = u(2,:);
k = interpRuta(R, s, R.kappa);
vc = max(vx, c.vmin);  L = p.ld + p.lt;
Fmd = p.mu_d*p.m*p.g*p.lt/L;  Fmt = p.mu_t*p.m*p.g*p.ld/L;
% neumatico suavizado: evita la esquina de la saturacion del modelo base
Fyd = Fmd*tanh(p.Cad*(d - (vy + p.ld*r)./vc)/Fmd);
Fyt = Fmt*tanh(p.Cat*(-(vy - p.lt*r)./vc)/Fmt);
sd = (vx.*cos(mu) - vy.*sin(mu))./max(1 - n.*k, 0.2);
dx = [sd; ...
      vx.*sin(mu) + vy.*cos(mu); ...
      r - k.*sd; ...
      (Fx - 0.5*p.rho*p.Cd*p.Af*vx.^2 - p.fr*p.m*p.g)/p.m + vy.*r; ...
      (Fyd + Fyt)/p.m - vx.*r; ...
      (p.ld*Fyd - p.lt*Fyt)/p.Iz];
end

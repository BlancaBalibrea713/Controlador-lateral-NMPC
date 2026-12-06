function [Fx, Fy] = neumaticoPacejka(kappa, alpha, Fz, Fz0, mu, Ca, pl)
% Fuerzas del neumatico con la formula magica de Pacejka.
%   Deslizamiento combinado: se calcula la fuerza total con el deslizamiento
%   total y se reparte en la direccion del deslizamiento, de modo que
%   frenar o acelerar reduce la fuerza lateral disponible.
%
%       s = sqrt(kappa^2 + tan(alpha)^2)
%       F = D*sin(C*atan(B*s - E*(B*s - atan(B*s))))
%       Fx = F*kappa/s,   Fy = F*tan(alpha)/s
%
%   D = mu*Fz*(1 + k*(Fz - Fz0)/Fz0): el coeficiente de agarre baja un poco
%   al aumentar la carga (sensibilidad a la carga), lo que hace que la
%   transferencia de carga reduzca el agarre total de cada eje.
%   B se elige para que, con la carga nominal, la rigidez de deriva B*C*D
%   sea la de la planta del curso (Cad, Cat). Sin deslizamiento combinado y
%   con angulos pequenos, el neumatico se comporta igual que el lineal.
D  = mu.*Fz.*(1 + pl.k_carga*(Fz - Fz0)./Fz0);
D  = max(D, 0);
B  = Ca./(pl.C*mu.*Fz0);
sy = tan(alpha);
s  = sqrt(kappa.^2 + sy.^2) + 1e-9;
Bs = B.*s;
F  = D.*sin(pl.C*atan(Bs - pl.E*(Bs - atan(Bs))));
Fx = F.*kappa./s;
Fy = F.*sy./s;
end

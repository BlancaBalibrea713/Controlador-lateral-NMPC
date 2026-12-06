function Fz = cargasRuedas(p, pl, ax, ay)
% Carga vertical de cada rueda [FL FR RL RR] con transferencia de carga.
%   Transferencia cuasiestatica:
%     longitudinal: al acelerar (ax > 0) pasa carga al eje trasero
%                   dFz = m*ax*h/L
%     lateral:      en una curva a izquierdas (ay > 0) pasa carga a las
%                   ruedas derechas (exteriores), repartida entre ejes según
%                   la rigidez a balanceo: dFz_eje = reparto*m*ay*h/via
L = p.ld + p.lt;
FzF = p.m*p.g*p.lt/L - p.m*ax*pl.h_cg/L;
FzR = p.m*p.g*p.ld/L + p.m*ax*pl.h_cg/L;
dF = pl.reparto_balanceo*p.m*ay*pl.h_cg/pl.tf;
dR = (1 - pl.reparto_balanceo)*p.m*ay*pl.h_cg/pl.tr;
Fz = max([FzF/2 - dF, FzF/2 + dF, FzR/2 - dR, FzR/2 + dR], 0);
end

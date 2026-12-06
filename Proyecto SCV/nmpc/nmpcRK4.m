function x = nmpcRK4(x, u, R, p, c)
% Integra un periodo Ts con RK4 (columnas independientes).
h = c.Ts/c.sub;
for i = 1:c.sub
    k1 = nmpcDinamica(x, u, R, p, c);
    k2 = nmpcDinamica(x + h/2*k1, u, R, p, c);
    k3 = nmpcDinamica(x + h/2*k2, u, R, p, c);
    k4 = nmpcDinamica(x + h*k3, u, R, p, c);
    x = x + h/6*(k1 + 2*k2 + 2*k3 + k4);
end
end

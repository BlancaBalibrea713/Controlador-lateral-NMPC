function [s, n, mu] = rutaFrenet(R, X, Y, psi, s_prev)
% Proyecta (X,Y,psi) sobre la ruta y devuelve coordenadas de Frenet.
ventana = 8; % Para limitar posibles confusiones con carriles cercanos
% Fase1: Busqueda aproximada
if nargin < 5 || isempty(s_prev) % Primera llamada
    [~, i] = min((R.x - X).^2 + (R.y - Y).^2);
    s = R.s(i);
else % Para el resto de llamadas 
    q = (s_prev-ventana : R.ds/2 : s_prev+ventana)';
    xq = interpRuta(R, q, R.x);  yq = interpRuta(R, q, R.y); 
    [~, j] = min((xq - X).^2 + (yq - Y).^2);
    s = q(j);
end
%Fase 2: Afinamiento (anula la componente tangencial)
for it = 1:3
    th = interpRuta(R, s, R.psi);
    s = s + cos(th)*(X - interpRuta(R,s,R.x)) + sin(th)*(Y - interpRuta(R,s,R.y));
end
th = interpRuta(R, s, R.psi);
dx = X - interpRuta(R,s,R.x);  dy = Y - interpRuta(R,s,R.y);
n  = -sin(th)*dx + cos(th)*dy;
mu = atan2(sin(psi - th), cos(psi - th));
end

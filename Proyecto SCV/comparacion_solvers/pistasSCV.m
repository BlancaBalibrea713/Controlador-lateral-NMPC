function [puntos, R] = pistasSCV(nombre)
% Pistas de las pruebas.
%   puntos = lista [x y] de la linea central (lo que recibe el controlador)
%   R      = la misma pista preparada para medir (crearRuta), solo para las
%            metricas de la simulacion.
%   'recta'    aceleracion: recta de 140 m
%   'adas'     seguimiento de lider: recta de 600 m
%   'circulo'  skidpad de la P2: radio central 9,125 m, carril de 3 m
%   'auto'     autocross de la P4/P5 (generarPista)
%   'fs'       circuito propio tipo FS (recta, horquilla, slalom, curvas)

ancho = 3;
switch nombre
    case 'recta'
        x = (-1:2:141)';  puntos = [x, 0*x];  cerrada = false;
    case 'adas'
        x = (-1:2:601)';  puntos = [x, 0*x];  cerrada = false;
    case 'circulo'
        Rc = 15.25/2 + 1.5;  th = linspace(0, 2*pi, 301)';  th(end) = [];
        puntos = [Rc*sin(th), -Rc*cos(th)];  cerrada = true;
    case 'auto'
        N = 240;  s = linspace(0, 2*pi, N+1)';  s(end) = [];
        puntos = [40*cos(s), 26*sin(s) + 6*sin(2*s)];  cerrada = true;
    case 'fs'
        Pw = [0 0;35 0;60 0;72 5;74 16;64 22;48 20;38 26;28 20;18 26;8 20;-2 26;-14 22; ...
              -22 30;-20 44;-8 50;8 48;16 40;28 38;42 44;56 52;50 64;30 66;0 66;-30 62; ...
              -48 48;-52 24;-44 6;-24 0];
        R0 = crearRuta(Pw, true, ancho, 0.5);
        Q = [R0.x(1:end-1), R0.y(1:end-1)];
        for it = 1:400     % suaviza hasta un radio minimo de unos 6 m
            Rt = crearRuta(Q, true, ancho, 0.5);
            if 1/max(abs(Rt.kappa)) >= 6, break; end
            Q = (circshift(Q,1) + 2*Q + circshift(Q,-1))/4;
        end
        Rt = crearRuta(Q, true, ancho, 1.0);
        puntos = [Rt.x(1:end-1), Rt.y(1:end-1)];  cerrada = true;
    otherwise
        error('Pista desconocida: %s', nombre);
end
R = crearRuta(puntos, cerrada, ancho);
end

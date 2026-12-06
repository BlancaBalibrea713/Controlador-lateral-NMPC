function [x, ok] = resolverQP(H, g, A, b, c)
% Resuelve  min 0.5*x'*H*x + g'*x  sujeto a  A*x <= b  con el
%   solver indicado en c.solver (solo existe en esta carpeta de comparacion):
%     'propio'   -> qpIPM, el solver del proyecto
%     'quadprog' -> quadprog de Optimization Toolbox
%     'ambos'    -> resuelve con los dos, usa la solucion del propio y
%                   guarda en REGISTRO_QP tiempos y diferencias de cada QP
global REGISTRO_QP
persistent opt
if isempty(opt)   % las opciones de quadprog se crean una sola vez
    opt = optimoptions('quadprog', 'Algorithm', 'interior-point-convex', 'Display', 'off');
end
switch c.solver
    case 'propio'
        [x, ok] = qpIPM(H, g, A, b);
    case 'quadprog'
        [x, ok] = conQuadprog(H, g, A, b, opt);
    case 'ambos'
        t0 = tic;  [x, ok] = qpIPM(H, g, A, b);          tp = toc(t0);
        t0 = tic;  [xq, okq] = conQuadprog(H, g, A, b, opt);  tq = toc(t0);
        J = @(z) 0.5*z'*H*z + g'*z;
        REGISTRO_QP(end+1,:) = [tp, tq, ...
            norm(x - xq, inf)/max(1, norm(xq, inf)), ...   % diferencia relativa de la solucion
            abs(J(x) - J(xq))/max(1, abs(J(xq))), ...      % diferencia relativa del coste
            ok, okq];
end
end

function [x, ok] = conQuadprog(H, g, A, b, opt)
[x, ~, flag] = quadprog((H + H')/2, g, full(A), b, [], [], [], [], [], opt);
ok = flag > 0 && ~isempty(x) && all(isfinite(x));
if ~ok, x = zeros(size(g)); end
end

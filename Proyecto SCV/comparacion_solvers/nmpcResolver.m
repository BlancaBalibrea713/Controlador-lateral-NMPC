function [U, info] = nmpcResolver(x0, U, up, R, p, c, Fx_libre)
% Resuelve el NMPC con SQP de Gauss-Newton condensado.
%   Variables: U = [delta; Fx] en los N pasos. Cada iteracion linealiza el
%   modelo, resuelve un QP (resolverQP: qpIPM o quadprog) y hace busqueda lineal.
N = c.N;  nu = 2*N;  ides = 1:2:nu;  iFx = 2:2:nu;
if ~Fx_libre
    % Con la fuerza impuesta desde fuera no se sigue la velocidad: si no, el
    % optimizador giraria el volante para frenar el coche arrastrando ruedas.
    c.wv = 0;
end
tasa = c.ddelta_max*c.Ts; %Para limitar los volantazos
info = struct('iters',0,'rechazos',0,'qp_fallos',0); % Reinicio los contadores
prev = up(1);       % proyecta el arranque en caliente a una entrada factible
% Proyecta el arranque en caliente respetando límites de dirección y tasa
for k = 1:N
    U(1,k) = min(max(min(max(U(1,k), prev-tasa), prev+tasa), -p.delta_max), p.delta_max);
    prev = U(1,k);
end
I = (1:N)';
Dd  = sparse(I, ides(I), 1, N, nu);
DFx = sparse(I, iFx(I),  1, N, nu);
% Diferencia entre pasos
Rd  = Dd  - sparse(I(2:end), ides(I(1:end-1)), 1, N, nu);
RFx = DFx - sparse(I(2:end), iFx(I(1:end-1)),  1, N, nu);
% Bucle SQP
for it = 1:c.its
    X = nmpcSimular(x0, U, R, p, c);
    [r0, aux] = nmpcResiduos(X, U, up, R, p, c); %Cálculo de residuos
    S = sensibilidades(X, U, R, p, c); % Cálculo del estado futuro por cambio de acción
    % Derivadas de referencia
    s = X(1,2:end)';  vx = X(4,2:end)';  d1 = 0.05;
    dnr = (interpRuta(R,s+d1,R.nref) - interpRuta(R,s-d1,R.nref))/(2*d1);
    dvr = (interpRuta(R,s+d1,R.vref) - interpRuta(R,s-d1,R.vref))/(2*d1);
    dmr = (interpRuta(R,s+d1,R.mref) - interpRuta(R,s-d1,R.mref))/(2*d1);
    dka = (interpRuta(R,s+d1,R.kappa) - interpRuta(R,s-d1,R.kappa))/(2*d1);
    ka  = interpRuta(R,s,R.kappa); %Curvatura en cada punto
    Ss = squeeze(S(1,:,:));  Sn = squeeze(S(2,:,:));  Sm = squeeze(S(3,:,:));
    Sv = squeeze(S(4,:,:));  Sy = squeeze(S(5,:,:));  Sr = squeeze(S(6,:,:));
    vc = aux.vc(:);
    Da = -(Sy + p.ld*Sr)./vc + full(Dd);
    % Jacobiano de los residuos
    J = [sqrt(aux.wn(:)).*(Sn - dnr.*Ss); ...
         sqrt(c.wmu)*(Sm - dmr.*Ss); ...
         sqrt(c.wv)*(Sv - dvr.*Ss); ...
         sqrt(c.wr)*(Sr - ka.*Sv - (vx.*dka).*Ss); ...
         sqrt(c.wvy)*Sy; ...
         sqrt(c.wc)*double(aux.n_act(:)).*Sn; ...
         sqrt(c.wa)*double(aux.a_act(:)).*Da; ...
         sqrt(c.rd)*full(Dd); sqrt(c.rdd)*full(Rd); ...
         sqrt(c.rF)*full(DFx); sqrt(c.rdF)*full(RFx)];
    % escalado: Fx se resuelve en kN para condicionar bien el QP
    esc = ones(nu,1);  esc(iFx) = 1000;
    Js = J.*esc';
    H = Js'*Js + 1e-8*eye(nu);  H = (H+H')/2;  g = Js'*r0; % Aproximación de Gauss-Newton
    Fup = p.Fx_drive_max*ones(N,1);
    lb = zeros(nu,1);  ub = lb;
    lb(ides) = -p.delta_max - U(1,:)';  ub(ides) = p.delta_max - U(1,:)';
    lb(iFx) = -p.Fx_brake_max - U(2,:)';  ub(iFx) = Fup - U(2,:)';
    if ~Fx_libre, lb(iFx) = 0;  ub(iFx) = 0; end
    d0 = diff([up(1), U(1,:)])';
    Ain = [Rd; -Rd].*esc';
    bin = max([tasa - d0; tasa + d0], 1e-4);
    % Resolución del QP
    if Fx_libre 
        lbs = lb./esc;  ubs = ub./esc;
        [zs, ok] = resolverQP(H, g, [Ain; eye(nu); -eye(nu)], [bin; ubs; -lbs], c);
        dU = zeros(nu,1);
        if ok, dU = zs.*esc; end
    else %Solo volante
        nd = numel(ides);
        [zs, ok] = resolverQP(H(ides,ides), g(ides), [Ain(:,ides); eye(nd); -eye(nd)], ...
                         [bin; ub(ides); -lb(ides)], c);
        dU = zeros(nu,1);
        if ok, dU(ides) = zs; end
    end
    if ~ok || any(~isfinite(dU)) % Caso de fallo o infinitos valores
        info.qp_fallos = info.qp_fallos + 1;  break;
    end
    du = [dU(ides)'; dU(iFx)'];  J0 = r0'*r0;  acept = false;
    for a = [1 0.5 0.25 0.1 0.03]
        Un = U + a*du;
        r1 = nmpcResiduos(nmpcSimular(x0,Un,R,p,c), Un, up, R, p, c);
        if r1'*r1 < J0, U = Un;  acept = true;  break; end
    end
    info.iters = info.iters + 1;
    if ~acept, info.rechazos = info.rechazos + 1;  break; end
end
end

function S = sensibilidades(X, U, R, p, c)
% S(i,k,j) = dx_i(k+1)/dU_j, con jacobianos por diferencias finitas
N = c.N;  nu = 2*N;  e = 1e-5;
% 9 copias de los N pares (estado, acción):
% Copia 0 queda sin tocar;
% copias 1 a 6 sirven para perturbar cada uno de los 6 estados;
% copias 7 y 8 sirven para perturbar las 2 acciones.
xx = repmat(X(:,1:N), 1, 9);  uu = repmat(U, 1, 9);
for i = 1:6,  xx(i, i*N+1:(i+1)*N) = xx(i, i*N+1:(i+1)*N) + e;  end
for i = 1:2,  uu(i, (6+i)*N+1:(7+i)*N) = uu(i, (6+i)*N+1:(7+i)*N) + e;  end
F = nmpcRK4(xx, uu, R, p, c);
f0 = F(:,1:N);
S = zeros(6, N, nu);  P = zeros(6, nu);
for k = 1:N
    A = zeros(6);  B = zeros(6,2);
    for i = 1:6,  A(:,i) = (F(:, i*N+k) - f0(:,k))/e;  end
    for i = 1:2,  B(:,i) = (F(:, (6+i)*N+k) - f0(:,k))/e;  end
    P = A*P;
    P(:, 2*k-1:2*k) = P(:, 2*k-1:2*k) + B;
    S(:,k,:) = P;
end
end

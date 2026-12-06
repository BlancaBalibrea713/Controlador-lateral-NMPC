function R = crearRuta(xy, cerrada, ancho, ds)
% Reparametriza una polilinea por longitud de arco.
% R contiene s, x, y, psi y kappa en una malla uniforme de paso ds.
if nargin < 4, ds = 0.25; end
xy = reshape(xy, [], 2);
if cerrada, xy = [xy; xy(1,:)]; end
for it = 1:3    % cada pasada aproxima mejor la longitud de arco
    d = [0; cumsum(hypot(diff(xy(:,1)), diff(xy(:,2))))];
    [ppx, ppy] = ajustar(d, xy, cerrada);
    u = (0:0.05:d(end))';   if u(end) < d(end), u = [u; d(end)]; end %#ok<AGROW>
    xu = ppval(ppx,u);  yu = ppval(ppy,u);
    du = [0; cumsum(hypot(diff(xu), diff(yu)))];
    m = size(xy,1);
    q = linspace(0, du(end), m)';
    xy = [interp1(du,xu,q,'pchip'), interp1(du,yu,q,'pchip')];
    if cerrada, xy(end,:) = xy(1,:); end
end
d = [0; cumsum(hypot(diff(xy(:,1)), diff(xy(:,2))))];
[ppx, ppy] = ajustar(d, xy, cerrada);
L = d(end);  n = round(L/ds);
R.L = L;  R.ds = L/n;  R.cerrada = cerrada;  R.ancho = ancho;
R.s = (0:n)'*R.ds;
R.x = ppval(ppx,R.s);  R.y = ppval(ppy,R.s);
d1x = ppval(derivarPP(ppx),R.s);  d1y = ppval(derivarPP(ppy),R.s);
d2x = ppval(derivarPP(derivarPP(ppx)),R.s);  d2y = ppval(derivarPP(derivarPP(ppy)),R.s);
R.psi = unwrap(atan2(d1y,d1x));
R.kappa = (d1x.*d2y - d1y.*d2x)./(d1x.^2 + d1y.^2).^1.5;
R.nref = zeros(size(R.s));  R.vref = zeros(size(R.s));  R.mref = zeros(size(R.s));
end

function [ppx, ppy] = ajustar(d, xy, cerrada)
if cerrada   % spline con extension periodica
    w = min(8, numel(d)-1);  Lc = d(end);
    t = [d(end-w:end-1)-Lc; d; d(2:w+1)+Lc];
    q = [xy(end-w:end-1,:); xy; xy(2:w+1,:)];
else
    t = d;  q = xy;
end
ppx = spline(t,q(:,1));  ppy = spline(t,q(:,2));
end

function dp = derivarPP(pp)
[br,c,l,k,dim] = unmkpp(pp);
dp = mkpp(br, c(:,1:k-1).*(k-1:-1:1), dim);
end

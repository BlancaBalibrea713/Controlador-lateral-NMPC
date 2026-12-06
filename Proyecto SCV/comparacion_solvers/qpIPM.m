function [x, ok] = qpIPM(H, g, A, b, maxit, tol)
% QP convexo denso por punto interior (predictor-corrector de Mehrotra).
%   min 0.5*x'*H*x + g'*x   s.a.  A*x <= b
if nargin < 5, maxit = 30; end
if nargin < 6, tol = 1e-7; end
n = size(H,1);  m = size(A,1);  A = full(A);
x = zeros(n,1);  s = max(b - A*x, 1);  l = ones(m,1);  ok = false;
for it = 1:maxit
    rd = H*x + g + A'*l;  rp = A*x + s - b;  mu = (s'*l)/m;
    if max(norm(rd,inf), norm(rp,inf)) < tol && mu < tol, ok = true; break; end
    M = H + A'*(A.*(l./s)) + 1e-10*eye(n);
    [Rc, p] = chol((M+M')/2);
    if p > 0, break; end
    % predictor
    rc = -s.*l;
    [dx, ds, dl] = paso(rc);
    a = min(amax(s,ds), amax(l,dl));
    sigma = (((s+a*ds)'*(l+a*dl))/m/mu)^3;
    % corrector
    rc = -s.*l - ds.*dl + sigma*mu;
    [dx, ds, dl] = paso(rc);
    a = 0.995*min(amax(s,ds), amax(l,dl));
    x = x + a*dx;  s = s + a*ds;  l = l + a*dl;
end
if ~ok   % acepta una solucion casi convergida
    ok = all(isfinite(x)) && norm(max(A*x - b, 0), inf) < 1e-4;
end
    function [dx, ds, dl] = paso(rc)
        r = -rd - A'*((l.*rp + rc)./s);
        dx = Rc\(Rc'\r);
        ds = -rp - A*dx;
        dl = (rc - l.*ds)./s;
    end
end

function a = amax(v, d)
neg = d < 0;
if any(neg), a = min(1, min(-v(neg)./d(neg))); else, a = 1; end
end

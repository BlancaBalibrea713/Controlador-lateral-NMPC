function v = interpRuta(R, s, a)
% Interpolacion lineal rapida en la malla uniforme de la ruta.
if R.cerrada
    s = mod(s, R.L);
else
    s = min(max(s, 0), R.L);
end
f = s/R.ds;  i = floor(f);
i = min(i, numel(a)-2);
w = f - i;
v = reshape(a(i+1), size(s)).*(1-w) + reshape(a(i+2), size(s)).*w;
end

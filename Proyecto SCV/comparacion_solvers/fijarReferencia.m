function R = fijarReferencia(R, nref, vref)
% Guarda desplazamiento, velocidad y orientacion de referencia.
R.nref = nref(:);  R.vref = vref(:);
R.mref = atan(gradient(R.nref, R.ds));
end

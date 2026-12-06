function X = nmpcSimular(x0, U, R, p, c)
% Propaga el modelo a lo largo del horizonte.
X = zeros(6, c.N+1);  X(:,1) = x0;
for k = 1:c.N
    X(:,k+1) = nmpcRK4(X(:,k), U(:,k), R, p, c);
end
end

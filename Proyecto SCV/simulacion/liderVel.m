function Vl = liderVel(t)
% Perfil de velocidad del coche lider de la P3: acelera, crucero, frena.
v_cru = 18;
if t < 8
    Vl = min(v_cru, 2.5*t);
elseif t < 14
    Vl = v_cru;
else
    Vl = max(8, v_cru - 3*(t-14));
end
end

function p = completarParametros(p)
% Prepara el struct p para el NMPC.
%   Los parametros del vehiculo salen siempre del p que recibe
%   controlLateral. Si falta alguno de los que necesita
%   el modelo de prediccion, se para con un error que dice cual.
%   Añade los ajustes propios del controlador (parametrosNMPC) y guarda una
%   copia de los parametros del vehiculo para el modelo de prediccion.
necesarios = {'m','g','rho','Cd','Af','fr','Fx_drive_max','Fx_brake_max', ...
              'mu_t','mu_d','ld','lt','Iz','Cad','Cat','delta_max','dt'};
faltan = necesarios(~isfield(p, necesarios));
if ~isempty(faltan)
    error('controlLateral:parametros', ...
        'Faltan parametros del vehiculo en p: %s', strjoin(faltan, ', '));
end
if ~isfield(p, 'nmpc'), p.nmpc = parametrosNMPC(); end
if ~isfield(p, 'nmpc_modelo')
    q = p;  if isfield(q,'path'), q = rmfield(q,'path'); end
    p.nmpc_modelo = q;
end
end

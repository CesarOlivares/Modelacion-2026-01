function P = params_rw()
%PARAMS_RW  Parametros del sistema: satelite 1-eje con una rueda de reaccion.
%
%   P = params_rw() devuelve un struct con TODOS los parametros del proyecto.
%   Es la unica fuente de verdad: ningun otro script define parametros.
%   Unidades SI. Convenciones (se fijan en T1.3 y no se cambian):
%     theta  [rad]      angulo de actitud del satelite (eje de rotacion)
%     w_w    [rad/s]    velocidad de la rueda RELATIVA al cuerpo
%     tau_w  [N*m]      torque que el motor ejerce sobre la rueda
%     H_w    [N*m*s]    momento angular de la rueda = J_w * w_w
%
%   Cada parametro lleva su origen en el comentario:
%     [clave]  = clave de \bibitem en informe/referencias.tex
%     [deriv]  = calculado a partir de otros parametros citados
%     [PEND]   = pendiente, se fija en T1.3 (valor provisorio NaN)
%
%   Estado: T1.0 (esqueleto). Solo se cargan valores con fuente.

% ---------------- Rueda de reaccion (clase CubeSat) ----------------
% Referencia de orden de magnitud: CubeWheel Small [cubewheel].
% VERIFICAR contra el PDF original antes de citar en el informe:
% fuentes secundarias reportan 1.7 mNms (folleto 2016) y 1.77 mNms (Gen 2).
P.rw.tau_max   = 0.23e-3;                 % [N*m]   torque maximo      [cubewheel]
P.rw.H_max     = 1.7e-3;                  % [N*m*s] momento maximo     [cubewheel]
P.rw.w_max     = 8000*2*pi/60;            % [rad/s] velocidad maxima (8000 rpm) [cubewheel]
P.rw.mass      = 0.060;                   % [kg]    masa del conjunto  [cubewheel]
P.rw.J_w       = P.rw.H_max / P.rw.w_max; % [kg*m^2] inercia del rotor  [deriv] J_w = H_max/w_max

% ---------------- Motor (BLDC / DC equivalente) ----------------
P.mot.R   = NaN;   % [ohm]      resistencia de armadura      [PEND T1.3]
P.mot.L   = NaN;   % [H]        inductancia de armadura      [PEND T1.3]
P.mot.K_t = NaN;   % [N*m/A]    constante de torque          [PEND T1.3]
P.mot.K_e = NaN;   % [V*s/rad]  constante de fem contraelectromotriz [PEND T1.3]
P.mot.b   = NaN;   % [N*m*s/rad] friccion viscosa de la rueda [PEND T1.3]
P.mot.T_c = NaN;   % [N*m]      friccion de Coulomb          [PEND T1.3 / A2]

% ---------------- Satelite (cuerpo rigido, 1 eje) ----------------
P.sat.J_B = NaN;   % [kg*m^2]   inercia del satelite sobre el eje [PEND T1.3]

% ---------------- Simulacion ----------------
P.sim.Ts = NaN;    % [s] paso / periodo de muestreo del controlador [PEND T1.5]
end

function P = params_rw()
%PARAMS_RW  Parametros del sistema: satelite 1-eje con una rueda de reaccion.
%
%   P = params_rw() devuelve un struct con TODOS los parametros del proyecto.
%   Es la unica fuente de verdad: ningun otro script define parametros.
%   Unidades SI. Convenciones (fijadas en T1.3, no se cambian):
%     theta  [rad]      angulo de actitud del satelite (eje de rotacion)
%     w_w    [rad/s]    velocidad de la rueda RELATIVA al cuerpo
%     tau_m  [N*m]      torque del motor sobre la rueda (= K_t*i)
%     H_w    [N*m*s]    momento angular relativo de la rueda = J_w * w_w
%     J_B    [kg*m^2]   inercia del cuerpo SIN el rotor de la rueda
%     El torque de reaccion sobre el cuerpo es de signo opuesto al del motor.
%
%   Origen de cada parametro (comentario a la derecha):
%     [clave]    = clave de \bibitem en informe/referencias.tex
%     [deriv]    = calculado a partir de otros parametros
%     [supuesto] = hipotesis de modelacion del equipo (NO medido ni citado);
%                  se reemplaza por identificacion en el Avance 2
%     [PEND]     = pendiente

% ---------------- Rueda de reaccion (clase CubeSat) ----------------
% Orden de magnitud: CubeWheel Small [cubewheel].
% VERIFICAR H_max contra el PDF original: fuentes secundarias reportan
% 1.7 mNms (folleto 2016) y 1.77 mNms (Gen 2).
P.rw.tau_max = 0.23e-3;                    % [N*m]    torque maximo         [cubewheel]
P.rw.H_max   = 1.7e-3;                     % [N*m*s]  momento maximo        [cubewheel]
P.rw.w_max   = 8000*2*pi/60;               % [rad/s]  velocidad maxima      [cubewheel]
P.rw.mass    = 0.060;                      % [kg]     masa del conjunto     [cubewheel]
P.rw.J_w     = P.rw.H_max / P.rw.w_max;    % [kg*m^2] inercia del rotor     [deriv] H_max/w_max

% ---------------- Motor (BLDC modelado como DC equivalente) ----------------
P.mot.V_max = 6.5;                         % [V]      tension de bus        [supuesto]
P.mot.K_e   = P.mot.V_max / P.rw.w_max;    % [V*s/rad] cte. fcem            [deriv] w_max ~ velocidad en vacio a V_max
P.mot.K_t   = P.mot.K_e;                   % [N*m/A]  cte. de torque        [deriv] igualdad en SI (conversion sin perdidas)
P.mot.R     = 10;                          % [ohm]    resistencia de fase eq. [supuesto]
P.mot.L     = 1e-3;                        % [H]      inductancia de fase eq. [supuesto]
P.mot.b     = 0.05*P.rw.tau_max/P.rw.w_max;% [N*m*s/rad] friccion viscosa    [supuesto] 5 % de tau_max a w_max
P.mot.I_max = P.rw.tau_max / P.mot.K_t;    % [A]      corriente para tau_max [deriv] (limite: Avance 2)
P.mot.T_c   = NaN;                         % [N*m]    friccion de Coulomb    [PEND Avance 2]

% ---------------- Satelite (cuerpo rigido, 1 eje) ----------------
% Bloque homogeneo 3U de 0.1 x 0.1 x 0.3 m y 4 kg, rotando sobre un eje
% transversal: J = m/12*(a^2+b^2) con a=0.1, b=0.3.      [supuesto]
P.sat.mass = 4;                            % [kg]
P.sat.J_B  = P.sat.mass/12*(0.1^2 + 0.3^2);% [kg*m^2]                      [supuesto]/[deriv]

% ---------------- Simulacion ----------------
P.sim.Ts = NaN;    % [s] periodo de muestreo del controlador [PEND T1.5]
end

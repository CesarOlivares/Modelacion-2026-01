function [A,B,E,C,D,sys] = modelo_rw(P)
%MODELO_RW  Modelo lineal (Avance 1) de un satelite de 1 eje con rueda de reaccion.
%
%   Estados  x = [theta; dtheta; w_w; i]
%     theta  [rad]    actitud del satelite
%     dtheta [rad/s]  velocidad angular inercial del satelite
%     w_w    [rad/s]  velocidad de la rueda relativa al cuerpo
%     i      [A]      corriente de armadura
%   Entradas u = [V; tau_d]    V = tension de armadura [V], tau_d = perturbacion [N*m]
%   Salidas  y = [theta; w_w]
%
%   Ecuaciones (informe, sec. "Modelo matematico"):
%     L di/dt      = V - R i - K_e w_w
%     J_B ddtheta  = tau_d - (K_t i - b w_w)
%     J_w (ddtheta + dw_w) = K_t i - b w_w
%
%   Uso:  P = params_rw();  [A,B,E,C,D,sys] = modelo_rw(P);
%   B es la columna de V y E la columna de tau_d; sys tiene ambas entradas.

JB = P.sat.J_B;  Jw = P.rw.J_w;
Kt = P.mot.K_t;  Ke = P.mot.K_e;
R  = P.mot.R;    L  = P.mot.L;   b = P.mot.b;
ji = 1/Jw + 1/JB;                 % inversa de la inercia reducida

A = [0 1 0          0;
     0 0 b/JB      -Kt/JB;
     0 0 -b*ji      Kt*ji;
     0 0 -Ke/L     -R/L];
B = [0; 0; 0; 1/L];               % entrada V
E = [0; 1/JB; -1/JB; 0];          % entrada tau_d
C = [1 0 0 0;
     0 0 1 0];
D = zeros(2,2);

sys = ss(A,[B E],C,D, ...
    'StateName',{'theta','dtheta','w_w','i'}, ...
    'InputName',{'V','tau_d'}, 'OutputName',{'theta','w_w'});
end

%VERIFICA_MODELO_RW  Verificacion numerica del modelo lineal del Avance 1.
%   Comprueba con cifras: (1) polos y constantes de tiempo, (2) conservacion
%   del momento angular con tau_d = 0, (3) velocidad de regimen de la rueda,
%   (4) funcion de transferencia analitica vs. numerica, (5) controlabilidad.
%   Escribe resultados/verifica_modelo_rw.txt y informe/figuras/fig_modelo_pulso.png.
%   Ejecutar desde la carpeta matlab:  matlab -batch "verifica_modelo_rw"

clear; clc;
here = fileparts(mfilename('fullpath'));
P = params_rw();
[A,B,E,C,~,sys] = modelo_rw(P); %#ok<ASGLU>
JB = P.sat.J_B; Jw = P.rw.J_w; Kt = P.mot.K_t; Ke = P.mot.K_e;
R = P.mot.R; L = P.mot.L; b = P.mot.b;

out = {};
out{end+1} = sprintf('=== Parametros ===');
out{end+1} = sprintf('J_B = %.6e kg m^2 | J_w = %.6e kg m^2 | J_B/J_w = %.1f', JB, Jw, JB/Jw);
out{end+1} = sprintf('K_t = K_e = %.6e | R = %.3f ohm | L = %.3e H | b = %.6e N m s/rad', Kt, R, L, b);
out{end+1} = sprintf('w_max = %.4f rad/s | H_max = %.6e N m s | I_max = %.6e A', P.rw.w_max, P.rw.H_max, P.mot.I_max);

% (1) polos
p = eig(A);
out{end+1} = sprintf('\n=== Polos de lazo abierto ===');
for k = 1:numel(p), out{end+1} = sprintf('  p%d = %.6e %+.6ei', k, real(p(k)), imag(p(k))); end
Jeq = Jw*JB/(Jw+JB);
tau_mec = Jeq*R/(Ke*Kt + R*b);      % constante electro-mecanica (L -> 0)
tau_ele = L/R;
out{end+1} = sprintf('  Jeq = %.6e kg m^2 | tau_mec = %.6f s | tau_ele = %.6e s | tau_mec/tau_ele = %.1f', Jeq, tau_mec, tau_ele, tau_mec/tau_ele);
polo_mec = -1/tau_mec;
out{end+1} = sprintf('  polo mecanico aproximado -1/tau_mec = %.6f 1/s', polo_mec);

% (2) conservacion del momento angular: pulso de tension, tau_d = 0
Tend = 2; t = linspace(0, Tend, 4001)';
V = 0.25*(t < 0.5);                   % pulso de 0.25 V durante 0.5 s
tau_d = zeros(size(t));
y = lsim(sys, [V tau_d], t, zeros(4,1));
x = lsim(ss(A,[B E],eye(4),zeros(4,2)), [V tau_d], t, zeros(4,1));
theta = x(:,1); dth = x(:,2); ww = x(:,3); cur = x(:,4);
Htot = JB*dth + Jw*(dth + ww);
out{end+1} = sprintf('\n=== Conservacion del momento angular (tau_d = 0, pulso 0.25 V, 0.5 s) ===');
out{end+1} = sprintf('  max |H_tot| = %.3e N m s (debe ser ~0, cond. inicial nula)', max(abs(Htot)));
out{end+1} = sprintf('  w_w(0.5 s) = %.4f rad/s | w_w(2 s) = %.4f rad/s', interp1(t,ww,0.5), ww(end));
out{end+1} = sprintf('  dtheta(2 s) = %.6e rad/s | -Jw*w_w/(JB+Jw) = %.6e rad/s', dth(end), -Jw*ww(end)/(JB+Jw));
out{end+1} = sprintf('  theta(2 s) = %.6e rad = %.4f deg', theta(end), rad2deg(theta(end)));
out{end+1} = sprintf('  pico de corriente = %.6e A  (I_max = %.6e A)  -> %.1f veces I_max', max(abs(cur)), P.mot.I_max, max(abs(cur))/P.mot.I_max);

% (2b) corriente pico con un pulso de 1 V (fuera del rango recomendado)
x1 = lsim(ss(A,[B E],eye(4),zeros(4,2)), [1.0*(t < 0.5) tau_d], t, zeros(4,1));
out{end+1} = sprintf('  con pulso de 1 V: pico de corriente = %.6e A = %.2f veces I_max', max(abs(x1(:,4))), max(abs(x1(:,4)))/P.mot.I_max);

% (3) regimen permanente con V constante
Vc = 0.25;
ww_ss_teo = Vc/(Ke + R*b/Kt);
t2 = linspace(0, 6, 6001)';
x2 = lsim(ss(A,[B E],eye(4),zeros(4,2)), [Vc*ones(size(t2)) zeros(size(t2))], t2, zeros(4,1));
out{end+1} = sprintf('\n=== Regimen con V = 0.25 V constante ===');
out{end+1} = sprintf('  w_w(6 s) simulada = %.6f rad/s | teorica V/(K_e + R b/K_t) = %.6f rad/s', x2(end,3), ww_ss_teo);

% (4) funcion de transferencia analitica vs numerica
s = tf('s');
Q = JB*Jw*L*s^2 + (JB*Jw*R + (JB+Jw)*L*b)*s + (JB+Jw)*(Ke*Kt + R*b);
G_ana = -Jw*Kt/(s*Q);
G_num = tf(sys(1,1));
wv = logspace(-2, 4, 400);
Ga = squeeze(freqresp(G_ana, wv)); Gn = squeeze(freqresp(G_num, wv));
err_tf = max(abs(Ga - Gn) ./ abs(Ga));
out{end+1} = sprintf('\n=== Theta/V: analitica vs numerica ===');
out{end+1} = sprintf('  error relativo maximo en 0.01-10000 rad/s = %.3e', err_tf);
out{end+1} = sprintf('  polos analiticos de G: 0 y raices de Q(s): %s', mat2str(roots([JB*Jw*L, JB*Jw*R+(JB+Jw)*L*b, (JB+Jw)*(Ke*Kt+R*b)]).',6));

% (5) orden minimo (controlabilidad desde cada entrada)
sV = minreal(ss(A,B,C(1,:),0), 1e-6, false);
out{end+1} = sprintf('\n=== Orden minimo de la realizacion ===');
out{end+1} = sprintf('  theta/V: orden %d de 4 (el modo del momento angular total no es alcanzable con V)', order(sV));
out{end+1} = sprintf('  rango obsv(A,C_theta) = %d de 4', rank(obsv(A,C(1,:))));

% (6) maniobra maxima por almacenamiento de momento
dth_max = P.rw.H_max/(JB+Jw);
out{end+1} = sprintf('\n=== Limites de maniobra ===');
out{end+1} = sprintf('  velocidad angular maxima del satelite (rueda de 0 a w_max): %.6f rad/s = %.4f deg/s', dth_max, rad2deg(dth_max));
out{end+1} = sprintf('  aceleracion angular maxima con tau_max: %.6e rad/s^2', P.rw.tau_max/JB);

txt = strjoin(out, newline);
disp(txt);
fid = fopen(fullfile(here,'..','resultados','verifica_modelo_rw.txt'),'w'); fprintf(fid,'%s\n',txt); fclose(fid);

% ---- figura ----
fig = figure('Position',[100 100 900 620]); theme(fig,'light');
tl = tiledlayout(3,1,'TileSpacing','compact');
nexttile; plot(t, V,'LineWidth',1.4); ylabel('V [V]'); grid on; title('Pulso de tension (\tau_d = 0)');
nexttile; yyaxis left; plot(t, ww,'LineWidth',1.4); ylabel('\omega_w [rad/s]');
          yyaxis right; plot(t, rad2deg(theta),'LineWidth',1.4); ylabel('\theta [deg]'); grid on;
nexttile; hold on;
plot(t, JB*dth*1e6,'LineWidth',1.4);
plot(t, Jw*(dth+ww)*1e6,'LineWidth',1.4);
plot(t, Htot*1e6,'k--','LineWidth',1.4);
ylabel('H [\muN m s]'); xlabel('t [s]'); grid on;
legend('Cuerpo J_B\theta''','Rueda J_w(\theta''+\omega_w)','Total','Location','east');
exportgraphics(fig, fullfile(here,'..','informe','figuras','fig_modelo_pulso.png'), 'Resolution', 300);

function pruebas = test_cubo
% Pruebas de Cubo.m: modelo, linealizacion, estabilidad, controladores y equivalencia con Simulink.
% Uso, desde matlab/: runtests('test_cubo')
pruebas = functiontests(localfunctions);
end

function testEquilibrioEsPuntoFijo(tc)
% El cubo vertical, en reposo y sin voltaje, no se mueve.
verifyEqual(tc, Cubo.derivadas(zeros(4,1), 0, Cubo.parametros()), zeros(4,1));
end

function testJacobianoNumericoIgualAnalitico(tc)
% La linealizacion numerica coincide con el Jacobiano escrito a mano (modelo del Avance 1).
p = Cubo.parametros(false); [A, B] = Cubo.linealizar(p);
I = p.I_barra; Iw = p.I_rueda; b = p.b_w; Mg = p.M_grav; Kt = p.K_t;
Aa = [0 1 0 0; Mg/I 0 b/I -Kt/I; -Mg/I 0 -b/Iw-b/I Kt/Iw+Kt/I; 0 0 -Kt/p.L -p.R/p.L];
verifyEqual(tc, A, Aa, 'AbsTol', 1e-5); verifyEqual(tc, B, [0; 0; 0; 1/p.L], 'RelTol', 1e-8);
end

function testUnPoloInestable(tc)
% Lazo abierto: exactamente un polo en el semiplano derecho, cercano a sqrt(m g d / I).
p = Cubo.parametros(false); polos = eig(Cubo.linealizar(p));
verifyEqual(tc, nnz(real(polos) > 0), 1);
verifyEqual(tc, max(real(polos)), sqrt(p.M_grav/p.I_barra), 'RelTol', 0.05);
end

function testRouthCuentaPolosInestables(tc)
% Los cambios de signo de la primera columna de Routh igualan los polos inestables.
A = Cubo.linealizar(Cubo.parametros(false)); c = Cubo.routh(poly(A));
verifyEqual(tc, nnz(diff(sign(c)) ~= 0), nnz(real(eig(A)) > 0));
end

function testAsignacionDePolos(tc)
% Las ganancias PID ubican los polos del modelo reducido en -5 y -14 +- 14,28j.
p = Cubo.parametros(false); c = Cubo.pidPolos(p, 20, 0.7, 5);
r = sort(roots([p.I_barra, c.Kd, c.Kp - p.M_grav, c.Ki]));
verifyEqual(tc, r, sort([-5; roots([1 28 400])]), 'AbsTol', 1e-9);
end

function testPIDDejaModoMarginal(tc)
% Con PID sobre theta el lazo cerrado de 5 estados tiene un polo en cero (velocidad de rueda libre).
p = Cubo.parametros(false); [A, B] = Cubo.linealizar(p);
polos = eig(Cubo.lazoCerradoPID(A, B, Cubo.pidPolos(p, 20, 0.7, 5), p));
verifyLessThan(tc, min(abs(polos)), 1e-6);
verifyLessThan(tc, max(real(polos(abs(polos) > 1e-6))), 0);
end

function testLQRIgualPythonYEstable(tc)
% El LQR discreto coincide con scipy (python/cubo.py) y deja todos los polos dentro del circulo unitario.
[c, Ad, Bd] = Cubo.lqrDiscreto(Cubo.parametros(false), [Cubo.DEG 0.5 300 10], Cubo.TS);
verifyEqual(tc, c.K, [-543.8153 -31.1318 -0.0655 0.0603], 'RelTol', 2e-3);
verifyLessThan(tc, max(abs(eig(Ad - Bd*c.K))), 1);
end

function testLinearizeIgualJacobiano(tc)
% La linealizacion de Simulink Control Design sobre cubo.slx tiene los mismos polos que el Jacobiano.
mdl = Cubo.construirSimulink(fullfile(tempdir, 'cubo_lin.slx'));
sys = Cubo.linealizarSimulink(mdl); close_system(mdl, 0);
A = Cubo.linealizar(Cubo.parametros(false));
verifyEqual(tc, sort(eig(sys.A), 'ComparisonMethod', 'real'), sort(eig(A), 'ComparisonMethod', 'real'), 'RelTol', 1e-6);
end

function testPIDRecuperaYSinControlCae(tc)
% Desde 5 grados el PID vuelve a la vertical en 3 s; sin control el cubo supera 45 grados.
p = Cubo.parametros(); x0 = [5*Cubo.DEG; 0; 0; 0];
[~, X] = Cubo.simular(p, Cubo.pidPolos(Cubo.parametros(false), 20, 0.7, 5), x0, 3);
verifyLessThan(tc, abs(X(end, 1)), 0.5*Cubo.DEG);
[~, X] = Cubo.simular(p, struct('tipo', 'lqr', 'K', zeros(1, 4)), x0, 1);
verifyGreaterThan(tc, abs(X(end, 1)), Cubo.ANGULO_CAIDA);
end

function testSimulinkIgualMatlab(tc)
% El modelo Simulink (ode4, mismo paso) reproduce la simulacion MATLAB del LQR con golpe.
mdl = Cubo.construirSimulink(fullfile(tempdir, 'cubo_prueba.slx'));
cs = struct('t_final', 3); P = Cubo.paramSimulink(true, 2);
[~, Xm] = Cubo.simularCaso(cs, P, 'matlab', mdl); [~, Xs] = Cubo.simularCaso(cs, P, 'simulink', mdl);
close_system(mdl, 0);
verifyLessThan(tc, max(abs(Xs(:, 1) - Xm(:, 1))), 0.05*Cubo.DEG);
end

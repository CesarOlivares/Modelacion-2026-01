function pruebas = test_cubo
% Pruebas de Cubo.m: modelo, linealizacion, estabilidad, controladores y equivalencia con Simulink.
% Uso, desde matlab/: runtests('test_cubo')
pruebas = functiontests(localfunctions);
end

% Dinamica y estabilidad en lazo abierto.
function testEquilibrioEsPuntoFijo(tc)
% El reposo sin entrada detecta torques residuales en la vertical.
verifyEqual(tc, Cubo.derivadas(zeros(4,1), 0, Cubo.parametros()), zeros(4,1));
end

function testJacobianoNumericoIgualAnalitico(tc)
% El Jacobiano manual detecta errores de signo o acoplamiento en A y B.
p = Cubo.parametros(false); [A, B] = Cubo.linealizar(p);
I = p.I_barra; Iw = p.I_rueda; b = p.b_w; Mg = p.M_grav; Kt = p.K_t;
Aa = [0 1 0 0; Mg/I 0 b/I -Kt/I; -Mg/I 0 -b/Iw-b/I Kt/Iw+Kt/I; 0 0 -Kt/p.L -p.R/p.L];
verifyEqual(tc, A, Aa, 'AbsTol', 1e-5); verifyEqual(tc, B, [0; 0; 0; 1/p.L], 'RelTol', 1e-8);
end

function testUnPoloInestable(tc)
% El polo gravitatorio positivo detecta una estabilizacion artificial sin control.
p = Cubo.parametros(false); polos = eig(Cubo.linealizar(p));
verifyEqual(tc, nnz(real(polos) > 0), 1);
verifyEqual(tc, max(real(polos)), sqrt(p.M_grav/p.I_barra), 'RelTol', 0.05);
end

function testRouthCuentaPolosInestables(tc)
% Contrastar Routh con los autovalores revela errores al construir la primera columna.
A = Cubo.linealizar(Cubo.parametros(false)); c = Cubo.routh(poly(A));
verifyEqual(tc, nnz(diff(sign(c)) ~= 0), nnz(real(eig(A)) > 0));
end

% Sintonia y estabilidad en lazo cerrado.
function testAsignacionDePolos(tc)
% El polinomio objetivo detecta ganancias intercambiadas en el modelo reducido.
p = Cubo.parametros(); c = Cubo.pidPolos(p);
r = sort(roots([p.I_barra, c.Kd, c.Kp - p.M_grav, c.Ki]));
polos = Cubo.POLOS_PID;
par = roots([1 2*polos(2)*polos(1) polos(1)^2]);
verifyEqual(tc, r, sort([-polos(3); par]), 'AbsTol', 1e-9);
end

function testPIDDejaModoMarginal(tc)
% El polo en cero evita atribuir al PID el control de la velocidad de la rueda.
p = Cubo.parametros(false); [A, B] = Cubo.linealizar(p);
polos = eig(Cubo.lazoCerradoPID(A, B, Cubo.pidPolos(p), p));
verifyLessThan(tc, min(abs(polos)), 1e-6);
verifyLessThan(tc, max(real(polos(abs(polos) > 1e-6))), 0);
end

function testMargenInferiorPID(tc)
% El polo dominante debe cambiar de signo en el limite inferior, sin contar el modo libre.
p = Cubo.parametros(false);
c = Cubo.pidPolos(p);
e = Cubo.estabilidad(p, c);
limite = 10^(e.Gm_dB/20);
verifyGreaterThan(tc, limite, 0);
verifyLessThan(tc, limite, 1);
[A, B] = Cubo.linealizar(p);
for factor = [0.99 1.01]
    polos = eig(Cubo.lazoCerradoPID(A, B*limite*factor, c, p));
    [~, libre] = min(abs(polos));
    polos(libre) = [];
    verifyEqual(tc, sign(max(real(polos))), sign(1 - factor));
end
end

function testLQRIgualPythonYEstable(tc)
% Comparar con Python detecta pesos distintos y el radio espectral revela realimentacion inestable.
[c, Ad, Bd] = Cubo.lqrDiscreto(Cubo.parametros());
res = fullfile(fileparts(fileparts(mfilename('fullpath'))), 'resultados');
lin = readtable(fullfile(res, 'lineal_python.csv'), 'TextType', 'string');
verifyEqual(tc, c.K, lin.valor(ismember(lin.magnitud, "K" + (1:4)))', 'AbsTol', 1e-9);
verifyLessThan(tc, max(abs(eig(Ad - Bd*c.K))), 1);
end

% Contraste entre implementaciones.
function testLinearizeIgualJacobiano(tc)
% El Jacobiano independiente revela bloques o conexiones incorrectas en la planta.
mdl = modeloTemporal(tc);
sys = CuboSimulink.linealizarSimulink(mdl);
A = Cubo.linealizar(Cubo.parametros(false));
verifyEqual(tc, sort(eig(sys.A), 'ComparisonMethod', 'real'), ...
    sort(eig(A), 'ComparisonMethod', 'real'), 'RelTol', 1e-6);
end

function testPIDRecuperaYSinControlCae(tc)
% Comparar el PID con voltaje nulo evita atribuir la recuperacion a la planta sola.
p = Cubo.parametros(); x0 = [5*Cubo.DEG; 0; 0; 0];
[~, X] = Cubo.simular(p, Cubo.pidPolos(Cubo.parametros(false)), Cubo.escenario(x0, 3));
verifyLessThan(tc, abs(X(end, 1)), 0.5*Cubo.DEG);
[~, X] = Cubo.simular(p, struct('tipo', 'lqr', 'K', zeros(1, 4)), Cubo.escenario(x0, 1));
verifyGreaterThan(tc, abs(X(end, 1)), Cubo.ANGULO_CAIDA);
end

function testSimulinkIgualMatlab(tc)
% La respuesta al golpe detecta un desfase entre los retenedores de Simulink y MATLAB.
mdl = modeloTemporal(tc);
cs = struct('t_final', 3); P = Cubo.paramSimulink(true, 2);
[~, Xm, Um] = Validacion.simularCaso(cs, P, 'matlab', mdl);
[~, Xs, Us] = Validacion.simularCaso(cs, P, 'simulink', mdl);
verifyLessThan(tc, max(abs(Xs - Xm), [], 'all'), 1e-6);
verifyLessThan(tc, max(abs(Us(1:end-1) - Um(1:end-1))), 1e-6);
verifyLessThanOrEqual(tc, max(abs(Xs(:,4))), P.I_max_A + 1e-10);
verifyLessThanOrEqual(tc, max(abs(Us)), P.V_max + 1e-10);
end

function mdl = modeloTemporal(tc)
% Cada prueba usa su propio diagrama para no sobrescribir una sesion de Simulink.
archivo = [tempname '.slx'];
mdl = CuboSimulink.construirSimulink(archivo);
tc.addTeardown(@delete, archivo);
tc.addTeardown(@close_system, mdl, 0);
end

function testReferenciaIncompleta(tc)
% Un CSV truncado no debe reducir silenciosamente la duracion del ensayo comparado.
carpeta = tempname;
mkdir(carpeta);
tc.addTeardown(@rmdir, carpeta, 's');
res = fullfile(fileparts(fileparts(mfilename('fullpath'))), 'resultados');
copyfile(fullfile(res, 'lineal_python.csv'), carpeta);
columnas = {'caso','t','theta','theta_dot','w','i','u'};
fila = table("a1_pid", 0, 0, 0, 0, 0, 0, 'VariableNames', columnas);
writetable(fila, fullfile(carpeta, 'validacion_python.csv'));
verifyError(tc, @() Validacion.leerReferencias(carpeta), 'Cubo:Muestreo');
end

% Limites del ESCON y corriente nominal del motor.
function testDriverEnAmbosSentidos(tc)
% La fem debe desplazar la ventana al frenar sin reducir la fuente ideal del A1.
p = Cubo.parametros();
orden = [40 -40 40 -40 2];
w = [400 -400 -100 100 0];
limite = p.R*p.I_max_A - p.K_t*100;
verifyEqual(tc, Cubo.actuador(orden, w, p), [p.V_max -p.V_max limite -limite 2], 'AbsTol', 1e-12);
verifyEqual(tc, Cubo.actuador(orden, w, Cubo.parametros(false)), [24 -24 24 -24 2]);
verifyEqual(tc, p.M_grav*sin(Cubo.anguloEstatico(p)), p.K_t*p.I_max_A, 'AbsTol', 1e-12);
end

function testCorrienteAlFrenar(tc)
% La corriente en el borde no puede crecer con la rueda girando contra la orden.
p = Cubo.parametros();
signos = [-1 1];
x = [zeros(2,2); -200*signos; p.I_max_A*signos];
dx = Cubo.derivadas(x, 100*signos, p);
verifyLessThanOrEqual(tc, max(signos.*dx(4,:)), 1e-10);
end

function testRMSHastaLaCaida(tc)
% Si se repite el estado tras apoyar una cara, el RMS no debe contar esa cola.
X = zeros(4,4);
X(2:end,1) = Cubo.ANGULO_CAIDA;
X(2:end,4) = 4;
verifyEqual(tc, Cubo.corrienteRMS(X), sqrt(8), 'AbsTol', 1e-12);
end

function testVelocidadEnVacio(tc)
% La velocidad a tension nominal verifica la fem y las unidades del catalogo.
p = Cubo.parametros();
for tension = [p.V_max Cubo.ALIMENTACION_V]
    p.V_max = tension;
    w = Cubo.velocidadVacio(p);
    verifyLessThan(tc, abs(w/Cubo.RPM/6700 - 1), 0.03);
    verifyLessThan(tc, w, p.V_max/p.K_t);
end
end

function testCoulombEnReposo(tc)
% La pendiente alrededor del cero detecta una regularizacion con unidades equivocadas.
p = Cubo.parametros();
h = 1e-7;
pendiente = (Cubo.friccion(h,p) - Cubo.friccion(-h,p))/(2*h);
verifyEqual(tc, pendiente, p.b_w + p.tau_c/p.w_suave, 'RelTol', 1e-8);
end

function testSesgoYCuantizacion(tc)
% El giro sesgado no debe confundirse con el angulo ni con la velocidad del encoder.
sesgo = 0.05*Cubo.DEG;
y = Sensores.medir(zeros(4,1), [0;sesgo;0.6*Sensores.PASO_W;-0.6*Sensores.PASO_I]);
verifyEqual(tc, y, [0;sesgo;Sensores.PASO_W;-Sensores.PASO_I]);
end

function testRetardoDeUnPeriodo(tc)
% El puente queda sin orden en la primera muestra y el LQI debe recuperar la vertical.
p = Cubo.parametros();
e = Cubo.escenario([Cubo.INCLINACION_RAD;0;0;0], Cubo.DURACION_S, retardo=1);
[~, X, U] = Cubo.simular(p,Cubo.lqiDiscreto(p),e);
verifyEqual(tc, U(1),0);
verifyGreaterThan(tc, U(2),0);
verifyLessThan(tc, max(abs(X(end-round(1/Cubo.TS):end,1))), Cubo.DEG);
end

function testLQIDisenoYSesgo(tc)
% La prueba de sesgo distingue la integral de giro de una integral de inclinacion.
p = Cubo.parametros();
[c, A, B] = Cubo.lqiDiscreto(p);
verifyLessThan(tc, max(abs(eig(A-B*c.K))),1);
e = Cubo.escenario(zeros(4,1), 20, sesgo=Cubo.DEG);
[~, X, U] = Cubo.simular(p,c,e);
verifyLessThan(tc, abs(X(end,3))/Cubo.RPM,100);
verifyLessThan(tc, abs(U(end)),1);
verifyLessThan(tc, max(abs(X(:,1))),Cubo.ANGULO_CAIDA);
end

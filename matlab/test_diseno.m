function pruebas = test_diseno
% Protege el criterio no lineal del PID y los margenes discretos de los cuatro reguladores.
pruebas = functiontests(localfunctions);
end

% Ensayos no lineales del PID.
function testGolpeDistingueE1yE2(tc)
% Si se omite la perturbacion, E2 queda identico a E1 y se falsea la optimizacion.
p = Cubo.parametros();
d = DisenoPID.evaluar(p, Cubo.pidPolos(p));
verifyGreaterThan(tc, d.itae(2), d.itae(1));
verifyLessThanOrEqual(tc, max(d.pico_A), p.I_max_A + 1e-9);
verifyGreaterThan(tc, d.pico_golpe_A, 0);
verifyLessThanOrEqual(tc, d.pico_golpe_A, d.pico_A(2));
verifyFalse(tc, any(d.caida));
end

function testRechazoDeCorrienteExcesiva(tc)
% Un pico en cualquiera de los dos casos debe invalidar incluso un buen ITAE.
p = Cubo.parametros();
d = struct('itae', [1 2], 'vrms_V', [1 1], 'pico_A', [0 p.I_max_A + 1], 'caida', [false false]);
verifyEqual(tc, DisenoPID.costo(d, p, 1), Inf);
d.pico_A(2) = p.I_max_A;
verifyEqual(tc, DisenoPID.costo(d, p, 1), 2.5);
d.caida(1) = true;
verifyEqual(tc, DisenoPID.costo(d, p, 1), Inf);
end

% Estabilidad interna y transferencia de retorno.
function testClasificacionDiscreta(tc)
% Un polo unitario con bloque de Jordan produce crecimiento, aunque su modulo sea uno.
verifyEqual(tc, Diseno.clasificar(diag([0.7 0.8])), "asintotica");
verifyEqual(tc, Diseno.clasificar(diag([1 0.8])), "marginal");
verifyEqual(tc, Diseno.clasificar([1 1; 0 1]), "inestable");
verifyEqual(tc, Diseno.clasificar(diag([1 1.01])), "inestable");
end

function testRetornoPID(tc)
% La cancelacion del integrador solo en el lazo escalar no debe borrar el modo libre interno.
p = Cubo.parametros();
c = Cubo.pidPolos(p);
[A, B] = Linealizacion.jacobiano(p, 1000*Cubo.RPM);
[Ad, Bd] = Cubo.discretizar(A, B, Cubo.TS);
[L, cerrado] = Diseno.retorno(Ad, Bd, c);
verifyLessThan(tc, min(abs(eig(cerrado)-1)), 1e-8);
verifyTrue(tc, isfinite(dcgain(L)));
verifyEqual(tc, Diseno.clasificar(cerrado), "marginal");
z = exp(1i*Cubo.POLOS_PID(1)*Cubo.TS);
salida = (z*eye(4)-Ad)\Bd;
voltaje = p.R/p.K_t*((c.Kp+c.Ki*Cubo.TS*z/(z-1))*salida(1)+c.Kd*salida(2));
verifyEqual(tc, evalfr(L, z), -voltaje, 'RelTol', 1e-6);
end

function testRealimentacionDeEstados(tc)
% Los polos de Riccati detectan un orden incorrecto de estados o el signo opuesto del retorno.
p = Cubo.parametros();
[c, Ad, Bd] = Cubo.lqrDiscreto(p);
[L, cerrado] = Diseno.retorno(Ad, Bd, c);
verifyEqual(tc, cerrado, Ad-Bd*c.K, 'AbsTol', 1e-10);
verifyEqual(tc, Diseno.clasificar(cerrado), "asintotica");
verifyEqual(tc, evalfr(L,-1), c.K*((-eye(4)-Ad)\Bd), 'AbsTol', 1e-9);
end

function testMargenesConPendienteDeDiseno(tc)
% Un retardo expresado en muestras o la confusion de planta y diseno altera la reserva del LQI.
p = Cubo.parametros();
c = Cubo.lqiDiscreto(p);
p.w_suave = Cubo.W_DISENO;
fila = Diseno.margenes(c, p, 0);
verifyEqual(tc, fila.clasificacion, "asintotica");
verifyGreaterThan(tc, fila.retardo_s, 0);
verifyLessThan(tc, fila.retardo_s, 1);
verifyTrue(tc, isfinite(fila.Ms));
verifyLessThan(tc, fila.MG_inferior_dB, 0);
verifyGreaterThan(tc, fila.MG_superior_dB, 0);
end

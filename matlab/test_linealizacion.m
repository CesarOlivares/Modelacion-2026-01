function pruebas = test_linealizacion
% Protege el Jacobiano y el criterio de error usados para evaluar el modelo local del cubo.
pruebas = functiontests(localfunctions);
end

% Familia de equilibrios.
function testEquilibrioEnAmbosSentidos(tc)
% Los dos signos de velocidad detectan un arrastre incorrecto al invertir la rueda.
p = Cubo.parametros();
for rpm = [-6000 -100 0 100 6000]
    [x,u] = Linealizacion.equilibrio(p,rpm*Cubo.RPM);
    verifyLessThan(tc, abs(u), p.V_max);
    verifyLessThan(tc, abs(x(4)), p.I_max_A);
    verifyEqual(tc, Cubo.derivadas(x,u,p), zeros(4,1), 'AbsTol', 1e-9);
end
end

function testDerivadaDeFriccion(tc)
% Diferenciar en reposo y fuera de el descubre si se omite la pendiente de tanh o del arrastre.
p = Cubo.parametros();
for w = [-100 0 100]
    [x,u] = Linealizacion.equilibrio(p,w);
    [A,B] = Linealizacion.jacobiano(p,w);
    h = 1e-6;
    d = h*eye(4);
    refA = (Cubo.derivadas(x+d,u,p) - Cubo.derivadas(x-d,u,p))/(2*h);
    refB = (Cubo.derivadas(x,u+h,p) - Cubo.derivadas(x,u-h,p))/(2*h);
    verifyEqual(tc, A, refA, 'AbsTol', 1e-6);
    verifyEqual(tc, B, refB, 'AbsTol', 1e-6);
end
end

function testCambioDeBaseSimulink(tc)
% Reordenar los integradores no debe confundirse con una diferencia en la planta.
[A,B] = Linealizacion.jacobiano(Cubo.parametros(),0);
P = eye(4);
P = P([4 1 2 3],:);
sys = ss(P*A*P',P*B,P',zeros(4,1));
verifyEqual(tc, Linealizacion.comparar(sys,A,B), zeros(1,3), 'AbsTol', 1e-10);
end

% Criterio del rango.
function testRangoHastaLaCaida(tc)
% Repetir la muestra de caida no debe inflar artificialmente el error posterior.
t = (0:3)'*Cubo.TS;
nl = [1; 2; 45; 45]*Cubo.DEG;
li = 1.2*nl;
li(end) = pi;
[~,porcentaje,fin] = LinealizacionRango.errorAngular(t,nl,li);
verifyEqual(tc, porcentaje, 20, 'AbsTol', 1e-10);
verifyEqual(tc, fin, 2*Cubo.TS);
end

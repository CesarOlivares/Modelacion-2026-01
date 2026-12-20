function pruebas = test_identificacion
% Protege la separacion temporal, los sensores y la validacion del motor bloqueado.
pruebas = functiontests(localfunctions);
end

% Reproducibilidad de la excitacion y la lectura.
function testSemillaFija(tc)
% Una llamada intermedia no debe alterar la excitacion ni el ruido del siguiente ensayo.
a = IdentificacionBanco.preparar("offset");
IdentificacionBanco.preparar("cruces");
b = IdentificacionBanco.preparar("offset");
verifyEqual(tc,a.entrada,b.entrada);
verifyEqual(tc,a.ruido,b.ruido);
end

function testDatosIncompletos(tc)
% Un registro truncado no puede desplazar silenciosamente la frontera de validacion.
ruta = [tempname '.csv'];
tc.addTeardown(@delete,ruta);
writetable(table(0,0,0,'VariableNames',{'t_s','u_V','w_rad_s'}),ruta);
verifyError(tc,@() Identificacion.leer(ruta,"cruces"),'Banco:Datos');
end

function testMedidaEncoder(tc)
% Los dos sentidos de giro deben usar el mismo incremento que el simulador del cubo.
w = [-1.2 -0.49 0 0.49 1.2]*Sensores.PASO_W;
verifyEqual(tc,IdentificacionBanco.cuantizar(w),[-1 0 0 0 1]*Sensores.PASO_W);
end

% Estructuras candidatas y evaluacion.
function testRegresionLibre(tc)
% La salida NARX debe depender de la prediccion anterior y responder con un retardo de entrada.
y = IdentificacionAjuste.recursion([-0.5 0 1 0 0 1],[1;0;0;0],0);
verifyEqual(tc,y,[0;1;0.5;0.25]);
end

function testSoloSePuntuaElUltimoTramo(tc)
% Un ajuste perfecto en entrenamiento no puede compensar una mala simulacion en validacion.
d.y = [0;0;-1;1];
d.prueba = 3:4;
[ajuste,rmse,local] = Identificacion.puntuar(d,zeros(4,1));
verifyEqual(tc,[ajuste rmse local],[0 1 1]);
end

function testMotorGrisEnReposo(tc)
% Un torque de friccion espurio arrancaria una rueda inicialmente quieta sin voltaje.
p = Cubo.parametros();
v = [p.K_t p.R p.I_rueda p.b_w p.tau_c];
entrada = zeros(30,1);
verifyEqual(tc,IdentificacionAjuste.motor(v,entrada,0,p),entrada);
end

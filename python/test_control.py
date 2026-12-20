"""Protege el control digital de referencia y las metricas usadas para contrastar con MATLAB."""

import numpy as np

from control import LQI, LQR, PID, PIDRueda, POLOS_PID
from modelo import ANGULO_CAIDA, DEG, RPM, TS, Parametros
from simulacion import (DURACION_GOLPE_S, INICIO_GOLPE_S, TORQUE_GOLPE_NM,
                        Escenario, PASOS_SENSOR, SESGO_GIRO, errores_sensores, medir, metricas, simular)

P = Parametros().avance1()


class MotorApagado:
    """Anula la entrada para aislar la caida libre de la accion del regulador."""

    def reiniciar(self, n):
        """Cada corrida empieza sin alimentacion."""
        self.entrada = np.zeros(n)

    def voltaje(self, y, planta):
        """Mantiene cero voltios independientemente de la medicion."""
        return self.entrada


# Diseno de los controladores sobre la planta viscosa.
def test_pid_asigna_los_polos_pedidos_en_el_modelo_reducido():
    # El polinomio objetivo detecta ganancias intercambiadas en el PID reducido.
    p = Parametros()
    pid = PID(p)
    polos = np.roots([p.I_barra, pid.Kd, pid.Kp - p.M_grav, pid.Ki])
    wn, zeta, p3 = POLOS_PID
    deseados = np.roots(np.polymul([1, p3], [1, 2 * zeta * wn, wn**2]))
    assert np.allclose(np.sort_complex(polos), np.sort_complex(deseados))


def test_lqr_discreto_estabiliza_el_modelo_lineal():
    # El radio espectral detecta un signo incorrecto en la realimentacion discreta.
    lqr = LQR(Parametros())
    assert np.max(np.abs(np.linalg.eigvals(lqr.Ad - lqr.Bd @ lqr.K))) < 1


# Respuesta no lineal y criterio de exito.
def test_pid_recupera_el_equilibrio_desde_cinco_grados():
    # La recuperacion desde cinco grados detecta un voltaje de control invertido.
    pid = PID(P)
    t, X, U = simular(P, pid, Escenario([5 * DEG, 0, 0, 0], 2.0))
    assert metricas(t, X, U)["exito"][0]


def test_sin_control_el_cubo_cae():
    # La caida sin motor evita clasificar como exitoso un estado congelado.
    t, X, U = simular(P, MotorApagado(), Escenario([DEG, 0, 0, 0], 1.0))
    assert not metricas(t, X, U)["exito"][0]


def test_pid_solo_integra_corridas_sin_saturar():
    # Un caso saturado no debe bloquear ni contaminar la integral de su vecino.
    pid = PID(P)
    pid.reiniciar(2)
    pid.voltaje(np.array([[1.0, 0, 0, 0], [DEG, 0, 0, 0]]), P)
    np.testing.assert_allclose(pid.integral, [0, DEG * TS])


def test_tiempo_de_establecimiento_por_corrida():
    # El A1 usa la ultima muestra fuera de banda, incluso si es la ultima del registro.
    t = np.arange(4) * TS
    x = np.zeros((4, 3, 4))
    x[1, 1, 0] = DEG
    x[-1, 2, 0] = DEG
    m = metricas(t, x, np.zeros((4, 3)))
    np.testing.assert_array_equal(m["ts_s"], [0, TS, 3 * TS])


def test_apoyar_una_cara_invalida_la_corrida():
    # Un retorno aparente a la vertical no debe compensar una caida previa en ningun sentido.
    t = np.array([0.0, 1.0, 2.0])
    x = np.zeros((3, 3, 4))
    x[0, :, 0] = [-ANGULO_CAIDA, 0, ANGULO_CAIDA]
    m = metricas(t, x, np.zeros((3, 3)))
    np.testing.assert_array_equal(m["exito"], [False, True, False])


def test_golpe_termina_en_el_instante_programado():
    # Incluir el extremo derecho alteraria el impulso respecto de los escalones de Simulink.
    ensayo = Escenario((0, 0, 0, 0), 3.0, golpe=True)
    assert ensayo.torque(INICIO_GOLPE_S - TS) == 0
    assert ensayo.torque(INICIO_GOLPE_S) == TORQUE_GOLPE_NM
    assert ensayo.torque(INICIO_GOLPE_S + DURACION_GOLPE_S) == 0


def test_golpe_con_driver_y_controladores_nominales():
    # El golpe puede exigir frenado con la rueda en marcha aun con un voltaje bajo.
    p = Parametros()
    ensayo = Escenario((5 * DEG, 0, 0, 0), 1.6, golpe=True)
    for ctrl in (PID(P), LQR(p)):
        t, x, u = simular(p, ctrl, ensayo)
        assert np.abs(u).max() <= p.V_max + 1e-12
        pico = np.abs(x[..., 3]).max()
        assert np.isclose(pico, p.I_max_A) and pico <= p.I_max_A + 1e-10
        assert metricas(t, x, u)["exito"][0]


def test_rms_excluye_el_estado_congelado_tras_caer():
    # Repetir la muestra final no puede aumentar el calentamiento estimado tras la caida.
    t = np.arange(4) * TS
    x = np.zeros((4, 1, 4))
    x[1:, 0, 0] = ANGULO_CAIDA
    x[1:, 0, 3] = 4
    m = metricas(t, x, np.zeros((4, 1)))
    np.testing.assert_allclose(m["i_rms_A"], [np.sqrt(8)])


def test_pid_suspende_integral_por_corriente_antes_de_saturar_el_bus():
    # A cinco grados la tension cabe en el bus, pero exige mas de 15 A en reposo.
    p = Parametros()
    pid = PID(P)
    pid.reiniciar(2)
    mediciones = np.array([[5 * DEG, 0, 0, 0], [-5 * DEG, 0, 0, 0]])
    orden = pid.voltaje(mediciones, p)
    assert np.all((p.R * p.I_max_A < np.abs(orden)) & (np.abs(orden) < p.V_max))
    np.testing.assert_array_equal(pid.integral, [0, 0])


def test_sensores_conservan_sesgo_del_giro_y_resolucion():
    # El promedio separa el error sistematico del ruido y el redondeo protege ambos signos.
    errores = errores_sensores(np.random.default_rng(0), 10000)
    assert np.isclose(errores[:, 1].mean(), SESGO_GIRO, rtol=0.03)
    x = np.zeros((1, 4))
    x[:, 2:] = [0.51, -0.51] * PASOS_SENSOR
    y = medir(x, [0, SESGO_GIRO, 0, 0])
    np.testing.assert_allclose(y[0], [0, SESGO_GIRO, PASOS_SENSOR[0], -PASOS_SENSOR[1]])


def test_pid_rueda_corrige_referencia():
    # Una rueda positiva exige inclinar la referencia en sentido contrario al giro.
    p = Parametros()
    ctrl = PIDRueda(p)
    ctrl.reiniciar(1)
    y = np.array([[-ctrl.Kw, 0, 1, 0]])
    np.testing.assert_allclose(ctrl.voltaje(y, p), [0])


def test_lqi_estabiliza_diseno_y_acumula_solo_giro():
    # Integrar el angulo en lugar de la rueda introduciria el sesgo en la referencia.
    p = Parametros()
    c = LQI(p)
    assert max(abs(np.linalg.eigvals(c.Ad - c.Bd @ c.K))) < 1
    c.reiniciar(1)
    c.voltaje(np.array([[DEG, 0, 2, 0]]), p)
    np.testing.assert_allclose(c.integral, [2 * TS])


def test_lqi_con_un_periodo_de_retardo():
    # Una cola mal inicializada adelanta la tension o impide la recuperacion.
    p = Parametros()
    ensayo = Escenario([5 * DEG, 0, 0, 0], 3, sensores=True, retardo=1)
    t, x, u = simular(p, LQI(p), ensayo)
    assert u[0, 0] == 0 and u[1, 0] > 0
    assert metricas(t, x, u)["exito"][0]


def test_lqi_descarga_rueda_con_sesgo():
    # El sesgo sostenido revela si la rueda sigue tomando velocidad al final de E3.
    p = Parametros()
    ensayo = Escenario([0, 0, 0, 0], 20, sesgo_rad=DEG, sensores=True, semilla=42)
    t, x, u = simular(p, LQI(p), ensayo)
    assert metricas(t, x, u)["exito"][0]
    assert abs(x[-1, 0, 2]) < 100 * RPM
    assert abs(u[-1, 0]) < 1

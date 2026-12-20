"""Protege el control digital de referencia y las metricas usadas para contrastar con MATLAB."""

import numpy as np

from control import LQR, PID, POLOS_PID
from modelo import ANGULO_CAIDA, DEG, TS, Parametros
from simulacion import (DURACION_GOLPE_S, INICIO_GOLPE_S, TORQUE_GOLPE_NM,
                        Escenario, metricas, simular)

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
    pid = PID(P)
    polos = np.roots([P.I_barra, pid.Kd, pid.Kp - P.M_grav, pid.Ki])
    wn, zeta, p3 = POLOS_PID
    deseados = np.roots(np.polymul([1, p3], [1, 2 * zeta * wn, wn**2]))
    assert np.allclose(np.sort_complex(polos), np.sort_complex(deseados))


def test_lqr_discreto_estabiliza_el_modelo_lineal():
    # El radio espectral detecta un signo incorrecto en la realimentacion discreta.
    lqr = LQR(P)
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
    for ctrl in (PID(P), LQR(P)):
        t, x, u = simular(p, ctrl, ensayo)
        assert np.abs(u).max() <= 23.52 + 1e-12
        assert 14 < np.abs(x[..., 3]).max() <= 15 + 1e-10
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

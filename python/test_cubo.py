"""Pruebas del modelo y los controladores del cubo. Ejecutar con: pytest test_cubo.py"""
import numpy as np
from cubo import DEG, LQR, PID, Parametros, derivadas, discretizar, linealizar, metricas, routh, simular

P = Parametros().sin_friccion_seca()


def jacobiano_analitico(p):
    """A y B obtenidos a mano desde las ecuaciones de Euler-Lagrange linealizadas en theta = 0."""
    I, Iw, M, Kt, b = p.I_barra, p.I_rueda, p.M_grav, p.K_t, p.b_w
    fila_th = np.array([M, 0, b, -Kt]) / I
    fila_w = np.array([0, 0, -b, Kt]) / Iw - fila_th
    A = np.array([[0, 1, 0, 0], fila_th, fila_w, [0, 0, -Kt / p.L, -p.R / p.L]])
    return A, np.array([[0], [0], [0], [1 / p.L]])


def test_equilibrio_vertical_es_punto_fijo():
    assert np.allclose(derivadas(np.zeros(4), 0.0, P), 0)


def test_linealizacion_numerica_coincide_con_la_analitica():
    A, B = linealizar(P)
    A_ref, B_ref = jacobiano_analitico(P)
    assert np.allclose(A, A_ref, rtol=1e-5) and np.allclose(B, B_ref, rtol=1e-5)


def test_lazo_abierto_tiene_un_polo_inestable_cercano_a_raiz_de_mgd_sobre_I():
    polos = np.linalg.eigvals(linealizar(P)[0])
    inestables = polos[polos.real > 0]
    assert len(inestables) == 1
    assert abs(inestables[0].real - np.sqrt(P.M_grav / P.I_barra)) / inestables[0].real < 0.05


def test_routh_cuenta_cambios_de_signo_igual_a_raices_inestables():
    coef = np.poly([-1, -2, 3, 4])
    cambios = np.sum(np.diff(np.sign(routh(coef))) != 0)
    assert cambios == 2


def test_pid_asigna_los_polos_pedidos_en_el_modelo_reducido():
    pid = PID.por_asignacion_de_polos(P, wn=20, zeta=0.7, p3=5)
    polos = np.roots([P.I_barra, pid.Kd, pid.Kp - P.M_grav, pid.Ki])
    deseados = np.roots(np.polymul([1, 5], [1, 2 * 0.7 * 20, 400]))
    assert np.allclose(np.sort_complex(polos), np.sort_complex(deseados))


def test_lqr_discreto_estabiliza_el_modelo_lineal():
    lqr = LQR(P, [1 * DEG, 0.5, 300.0, 10.0])
    assert np.max(np.abs(np.linalg.eigvals(lqr.Ad - lqr.Bd @ lqr.K))) < 1


def test_discretizacion_conserva_el_polo_inestable():
    A, B = linealizar(P)
    Ad, _ = discretizar(A, B, 2e-3)
    assert np.isclose(np.max(np.abs(np.linalg.eigvals(Ad))), np.exp(2e-3 * np.max(np.linalg.eigvals(A).real)))


def test_pid_recupera_el_equilibrio_desde_cinco_grados():
    pid = PID.por_asignacion_de_polos(P, wn=20, zeta=0.7, p3=5)
    t, X, U = simular(P, pid, [5 * DEG, 0, 0, 0], 2.0)
    assert metricas(t, X, U)["exito"][0]


def test_sin_control_el_cubo_cae():
    nulo = type("Nulo", (), {"reiniciar": lambda s, n: None, "voltaje": lambda s, y: np.zeros(len(y))})()
    t, X, U = simular(P, nulo, [1 * DEG, 0, 0, 0], 1.0)
    assert not metricas(t, X, U)["exito"][0]

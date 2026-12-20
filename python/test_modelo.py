"""Protege el modelo de referencia que se contrasta con MATLAB y Simulink."""

import numpy as np

from modelo import TS, Parametros, derivadas, discretizar, friccion, linealizar, routh

P = Parametros().sin_friccion_seca()


def jacobiano_analitico(p):
    """Referencia independiente para detectar errores de signo en las diferencias centrales."""
    I, Iw, M, Kt, b = p.I_barra, p.I_rueda, p.M_grav, p.K_t, p.b_w
    fila_th = np.array([M, 0, b, -Kt]) / I
    fila_w = np.array([0, 0, -b, Kt]) / Iw - fila_th
    A = np.array([[0, 1, 0, 0], fila_th, fila_w, [0, 0, -Kt / p.L, -p.R / p.L]])
    return A, np.array([[0], [0], [0], [1 / p.L]])


# Equilibrio y estabilidad local del modelo de Euler-Lagrange.
def test_equilibrio_vertical_es_punto_fijo():
    # El reposo vertical debe persistir para descartar torques residuales sin entrada.
    assert np.allclose(derivadas(np.zeros(4), 0.0, P), 0)


def test_linealizacion_numerica_coincide_con_la_analitica():
    # El Jacobiano manual detecta signos o acoplamientos incorrectos en A y B.
    A, B = linealizar(P)
    A_ref, B_ref = jacobiano_analitico(P)
    assert np.allclose(A, A_ref, rtol=1e-5) and np.allclose(B, B_ref, rtol=1e-5)


def test_lazo_abierto_tiene_un_polo_inestable_cercano_a_raiz_de_mgd_sobre_I():
    # El polo gravitatorio positivo detecta una planta que se estabiliza por error.
    polos = np.linalg.eigvals(linealizar(P)[0])
    inestables = polos[polos.real > 0]
    assert len(inestables) == 1
    assert abs(inestables[0].real - np.sqrt(P.M_grav / P.I_barra)) / inestables[0].real < 0.05


def test_routh_cuenta_cambios_de_signo_igual_a_raices_inestables():
    # Dos raices positivas conocidas detectan un conteo incorrecto de cambios de signo.
    coef = np.poly([-1, -2, 3, 4])
    cambios = np.sum(np.diff(np.sign(routh(coef))) != 0)
    assert cambios == 2


def test_discretizacion_conserva_el_polo_inestable():
    # El mapeo exponencial detecta errores de unidades en el periodo de muestreo.
    A, B = linealizar(P)
    Ad, _ = discretizar(A, B, TS)
    assert np.isclose(np.max(np.abs(np.linalg.eigvals(Ad))), np.exp(TS * np.max(np.linalg.eigvals(A).real)))


def test_friccion_al_invertir_el_giro():
    # Al invertir la rueda la friccion cambia de signo sin saltar en reposo.
    w = np.array([-1e-8, 0, 1e-8])
    torque = friccion(w, Parametros())
    assert torque[0] == -torque[2] < 0
    assert torque[1] == 0
    assert abs(torque[2]) < 1e-8

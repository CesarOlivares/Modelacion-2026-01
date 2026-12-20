"""Protege el modelo de referencia que se contrasta con MATLAB y Simulink."""

import numpy as np

from modelo import (ALIMENTACION_V, RPM, TS, Parametros, actuador, derivadas,
                    discretizar, friccion, linealizar, routh, velocidad_vacio)

P = Parametros().avance1()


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


# Limites del ESCON 50/5 y balance estatico de torques.
def test_driver_respeta_bus_y_corriente_en_ambos_sentidos():
    # La fuerza contraelectromotriz desplaza la ventana de tension al invertir la rueda.
    p = Parametros()
    orden = np.array([40, -40, 40, -40, 2.0])
    w = np.array([400, -400, -100, 100, 0])
    limite = p.R * p.I_max_A - p.K_t * 100
    np.testing.assert_allclose(actuador(orden, w, p), [p.V_max, -p.V_max, limite, -limite, 2])
    np.testing.assert_allclose(actuador(orden, w, P), [24, -24, 24, -24, 2])


def test_corriente_en_el_limite_no_crece():
    # Una orden extrema no debe empujar la corriente fuera de la banda ni al frenar.
    p = Parametros()
    signos = np.array([-1, 1])
    x = np.zeros((2, 4))
    x[:, 2] = -200 * signos
    x[:, 3] = signos * p.I_max_A
    dx = derivadas(x, 100 * signos, p)
    assert np.all(signos * dx[:, 3] <= 1e-10)


def test_equilibrio_estatico_del_actuador():
    # Detecta confusiones entre la corriente nominal del motor y el pico del driver.
    p = Parametros()
    assert np.isclose(p.M_grav * np.sin(p.theta_max_rad), p.K_t * p.I_max_A)


def test_motor_bloqueado_en_vacio():
    # La cifra de catalogo a 24 V detecta errores de rpm o de fuerza contraelectromotriz.
    for p in (Parametros(V_max=ALIMENTACION_V), Parametros()):
        w = velocidad_vacio(p)
        assert w < p.V_max / p.K_t
        assert abs(w / RPM / 6700 - 1) < 0.03


def test_equilibrio_con_giro_en_ambos_sentidos():
    # La corriente de equilibrio debe compensar todas las perdidas sin acelerar el cubo.
    p = Parametros()
    for w in (-1000 * RPM, 1000 * RPM):
        i = friccion(w, p) / p.K_t
        u = p.R * i + p.K_t * w
        np.testing.assert_allclose(derivadas(np.array([0, 0, w, i]), u, p), 0, atol=1e-10)

"""Regresiones del protocolo integrado con ensayos pequeños y deterministas."""

from dataclasses import replace

import numpy as np

from avance2 import malla_frontera, wilson
from metricas_avance2 import final_en_banda, medidas
from modelo import ANGULO_CAIDA, DEG, Parametros, derivadas
from simulacion import Escenario


def test_desplazamiento_lateral_cambia_el_equilibrio():
    p = replace(Parametros(), delta_cm=0.003)
    theta_e = -np.arctan(p.delta_cm / p.d)
    np.testing.assert_allclose(derivadas(np.array([theta_e, 0, 0, 0]), 0.0, p), 0, atol=1e-12)
    assert derivadas(np.zeros(4), 0.0, p)[1] > 0


def test_pulsos_conservan_la_amplitud_de_cada_corrida():
    amplitudes = np.array([0.5, 1.0])
    caso = Escenario((0, 0, 0, 0), 5, pulsos_s=(1.5, 2.5), par_pulso_Nm=amplitudes)
    np.testing.assert_equal(caso.torque(1.5), amplitudes)
    assert caso.torque(1.52) == 0
    np.testing.assert_equal(caso.torque(2.51), amplitudes)


def test_exito_fisico_se_distingue_de_la_vertical():
    t = np.linspace(0, 2, 11)
    x = np.zeros((len(t), 1, 4))
    x[:, 0, 0] = DEG
    fisico, vertical = final_en_banda(t, x, DEG)
    assert fisico[0] and not vertical[0]


def test_energia_no_incluye_la_cola_de_una_caida():
    t = np.arange(0, 3, 0.1)
    x = np.zeros((len(t), 4))
    x[10:, 0] = ANGULO_CAIDA
    x[:, 3] = 2.0
    p = Parametros()
    r = medidas(t, x, np.zeros_like(t), p)
    assert r["caida_s"] == 1.0
    assert r["w_res_rpm"] is None and r["MSE_rad2"] is None
    assert np.isclose(r["E_cu_J"], 4*p.R)


def test_frontera_reporta_recuperaciones_aisladas_sin_unirlas_a_la_region():
    _, _, r = malla_frontera(lambda a: (a < 1.25) | (a >= 2.0),
                            np.arange(0, 2.5, 0.5), 0.125)
    assert r["maximo_contiguo"] == 1.125 and r["primer_fallo"] == 1.25
    assert r["exitos_posteriores"] == 1


def test_wilson_da_intervalo_para_exito_total_y_nulo():
    inf, sup = wilson(500, 500)
    assert 99 < inf < sup == 100
    inf, sup = wilson(0, 500)
    assert inf == 0 < sup < 1

"""Genera entradas y curvas de referencia para el verificador de MATLAB/Simulink."""

from dataclasses import replace
from pathlib import Path

from avance2 import LIMITE_CONTINUO_A, P, SALIDA, X5, X0, corrida, csv_en, escenario_repetido, reguladores
from modelo import DEG
from simulacion import Escenario

CODIGO_CTRL = {"PID": 1, "LQR": 2, "PID-rueda": 3, "LQI": 4}


def exportar(destino):
    nominal = replace(P, I_max_A=LIMITE_CONTINUO_A)
    golpe = Escenario(X5, 5.0, golpe=True)
    casos = [("referencia_A1", "PID", P.avance1(), Escenario(X5, 3, golpe=True), False)]
    casos += [(f"golpe5_{c.lower().replace('-', '_')}", c, nominal, golpe, True) for c in CODIGO_CTRL]
    casos += [
        ("corriente_motor_pid", "PID", replace(P,I_max_A=2.36), golpe, True),
        ("pico15_lqi", "LQI", replace(P,I_max_A=15.0), golpe, True),
        ("repetidos_pid", "PID", nominal, escenario_repetido(), True),
        ("repetidos_lqi", "LQI", nominal, escenario_repetido(), True),
        ("centro_masa_lqi", "LQI", replace(nominal,delta_cm=.003), Escenario(X5,12,golpe=True), True),
        ("sesgo_lqi", "LQI", nominal, Escenario(X0,12,sesgo_rad=DEG), True),
    ]
    controles, fichas, datos = reguladores(), [], []
    for nombre, ctrl, p, sc, completo in casos:
        t, x, u = corrida(p, controles[ctrl], sc)
        fichas.append({"caso":nombre, "controlador":CODIGO_CTRL[ctrl], "completo":int(completo),
                       "theta0_rad":sc.x0[0], "duracion_s":sc.duracion_s, "i_max_A":p.I_max_A,
                       "delta_m":p.delta_cm, "sesgo_rad":sc.sesgo_rad,
                       "n_golpes":len(sc.pulsos_s) if sc.pulsos_s else int(sc.golpe)})
        datos.extend({"caso":nombre, "t_s":tt, "theta":xx[0], "theta_dot":xx[1],
                      "w":xx[2], "i":xx[3], "u":uu}
                     for tt,xx,uu in zip(t,x[:,0],u[:,0]))
    csv_en(destino, "casos", fichas)
    csv_en(destino, "python", datos)


if __name__ == "__main__":
    exportar(Path(SALIDA) / "validacion_entrada")

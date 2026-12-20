"""Genera las tablas, figuras y trayectorias de referencia para MATLAB y Simulink."""

import csv
from dataclasses import replace
from pathlib import Path

import numpy as np

from control import LQR, PID
from figuras import (graficar_caida, graficar_frecuencia, graficar_montecarlo,
                     graficar_polos, graficar_respuestas)
from modelo import DEG, I_NOMINAL_MOTOR_A, Parametros, linealizar, routh
from simulacion import (INICIO_GOLPE_S, RUIDO_RAD, Escenario, lazo_abierto,
                        metricas, montecarlo, simular)

RESULTADOS = Path(__file__).resolve().parents[1] / "resultados"
GOLPE = Escenario((5 * DEG, 0, 0, 0), 3.0, golpe=True)
SESGO = Escenario((0, 0, 0, 0), 20.0, sesgo_rad=DEG)


def guardar_csv(nombre, filas):
    """Escribe una lista de diccionarios en resultados/<nombre>."""
    RESULTADOS.mkdir(exist_ok=True)
    with open(RESULTADOS / nombre, "w", newline="", encoding="utf-8") as f:
        escritor = csv.DictWriter(f, fieldnames=list(filas[0]))
        escritor.writeheader()
        escritor.writerows(filas)


def fila_csv(etiqueta, m, j=0):
    """Extrae la corrida j de un diccionario de metricas, redondeado para las tablas del informe."""
    return {"caso": etiqueta, **{k: (bool(v[j]) if k == "exito" else round(float(v[j]), 5)) for k, v in m.items()}}


def tabla_metricas(respuestas, escenario, sufijo=""):
    """Separa la recuperacion inicial de la respuesta al golpe."""
    filas = []
    for nombre, (t, x, u) in respuestas.items():
        tramo = t < INICIO_GOLPE_S if escenario.golpe else slice(None)
        filas.append(fila_csv(nombre + sufijo, metricas(t[tramo], x[tramo], u[tramo])))
    return filas


def analizar_estabilidad(p, pid):
    """Evalua el PID continuo sobre la planta del A1 antes de simular el control digital."""
    A, B = linealizar(p)
    cerrado = pid.matriz_lazo_cerrado(A, B)
    polos = {"lazo_abierto": np.linalg.eigvals(A), "lazo_cerrado_pid": np.linalg.eigvals(cerrado)}
    guardar_csv("estabilidad_a1.csv", [
        {"tipo": tipo, "polo": f"{z.real:.3f}{z.imag:+.3f}j"}
        for tipo, valores in polos.items() for z in valores
    ])
    graficar_caida(*lazo_abierto(p, A))
    graficar_polos(*polos.values())
    graficar_frecuencia(pid, A, B)
    print("Primera columna de Routh:", np.round(routh(np.poly(cerrado)), 4))


def comparar(p, controladores, escenario):
    """Cada regulador recibe la misma perturbacion y la misma realizacion de ruido."""
    return {nombre: simular(p, ctrl, escenario) for nombre, ctrl in controladores.items()}


def exportar_validacion(casos, pid, lqr):
    """Exporta casos sin ruido y ganancias para aislar las diferencias numericas entre lenguajes."""
    with open(RESULTADOS / "validacion_python.csv", "w", newline="", encoding="utf-8") as f:
        f.write("caso,t,theta,theta_dot,w,i,u\n")
        for nombre, (t, X, U) in casos.items():
            f.writelines(f"{nombre}," + ",".join(f"{v:.17g}" for v in (tk, *X[k, 0], U[k, 0])) + "\n"
                         for k, tk in enumerate(t))
    A, _ = linealizar(pid.p)
    valores = {**{f"A{f + 1}{c + 1}": A[f, c] for f in range(4) for c in range(4)},
               **{f"K{c + 1}": lqr.K[0, c] for c in range(4)}, "Kp": pid.Kp, "Ki": pid.Ki, "Kd": pid.Kd}
    guardar_csv("lineal_python.csv", [{"magnitud": k, "valor": f"{v:.17g}"} for k, v in valores.items()])


def entrega1(p, pid):
    """Conserva el ensayo viscoso como referencia comun para los tres simuladores."""
    analizar_estabilidad(p, pid)
    respuestas = {"PID": simular(p, pid, GOLPE)}
    graficar_respuestas("fig_a1_pid.png", respuestas)
    # Respeta el esquema del CSV entregado en el A1.
    fila = tabla_metricas(respuestas, GOLPE, ", theta0 = 5 grados")[0]
    fila.pop("i_rms_A")
    guardar_csv("metricas_a1.csv", [fila])
    return respuestas["PID"]


def entrega2(p, controladores, sesgos):
    """Contrasta PID y LQR con friccion completa, ruido e incertidumbre parametrica."""
    ensayo = replace(GOLPE, ruido_rad=RUIDO_RAD)
    respuestas = comparar(p, controladores, ensayo)
    graficar_respuestas("fig_a2_comparacion.png", respuestas)
    graficar_respuestas("fig_a2_sesgo.png", sesgos)
    tabla = tabla_metricas(respuestas, ensayo) + tabla_metricas(sesgos, SESGO, ", sesgo de 1 grado")
    guardar_csv("metricas_a2.csv", tabla)
    guardar_csv("actuador_a2.csv", [{
        "V_max_V": p.V_max,
        "I_max_A": p.I_max_A,
        "I_nominal_motor_A": I_NOMINAL_MOTOR_A,
        "theta_max_deg": round(float(p.theta_max_rad / DEG), 5),
    }])
    resumen, itae = montecarlo(p, controladores)
    guardar_csv("montecarlo_a2.csv", resumen)
    graficar_montecarlo(itae)
    for fila in tabla + resumen:
        print(fila)


def main():
    """Disena una vez sobre la planta viscosa y reutiliza las trayectorias sin ruido."""
    p = Parametros()
    p1 = p.avance1()
    pid, lqr = PID(p1), LQR(p1)
    controladores = {"PID": pid, "LQR": lqr}
    casos = {"a1_pid": entrega1(p1, pid)}
    sesgos = comparar(p, controladores, SESGO)
    for prefijo, respuestas in (("a2", comparar(p, controladores, GOLPE)), ("sesgo", sesgos)):
        casos.update({f"{prefijo}_{nombre.lower()}": datos for nombre, datos in respuestas.items()})
    exportar_validacion(casos, pid, lqr)
    entrega2(p, controladores, sesgos)


if __name__ == "__main__":
    main()

"""Genera las tablas, figuras y trayectorias de referencia para MATLAB y Simulink."""

import csv
from dataclasses import replace
from pathlib import Path

import numpy as np

from control import LQI, LQR, PID, PIDRueda
from figuras import (graficar_caida, graficar_frecuencia, graficar_montecarlo,
                     graficar_polos, graficar_respuestas)
from modelo import (ALIMENTACION_V, DEG, I_NOMINAL_MOTOR_A, RPM, TS, Parametros,
                    linealizar, routh, velocidad_vacio)
from simulacion import (INICIO_GOLPE_S, Escenario, errores_sensores, lazo_abierto,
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
    valores = {k: bool(v[j]) if k == "exito" else round(float(v[j]), 5) for k, v in m.items()}
    return {"caso": etiqueta, **valores}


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


def exportar_validacion(casos, pid, lqr, lqi):
    """Exporta trayectorias y ganancias para aislar diferencias numericas entre lenguajes."""
    with open(RESULTADOS / "validacion_python.csv", "w", newline="", encoding="utf-8") as f:
        f.write("caso,t,theta,theta_dot,w,i,u\n")
        for nombre, (t, X, U) in casos.items():
            f.writelines(f"{nombre}," + ",".join(f"{v:.17g}" for v in (tk, *X[k, 0], U[k, 0])) + "\n"
                         for k, tk in enumerate(t))
    A, _ = linealizar(pid.p)
    valores = {**{f"A{f + 1}{c + 1}": A[f, c] for f in range(4) for c in range(4)},
               **{f"K{c + 1}": lqr.K[0, c] for c in range(4)}, "Kp": pid.Kp, "Ki": pid.Ki, "Kd": pid.Kd}
    valores.update({f"KI{c + 1}": lqi.K[0, c] for c in range(5)})
    valores["Kw"] = PIDRueda.Kw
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


class Comparacion:
    """Agrupa las variantes de Coulomb para integrar una vez por escenario."""

    def __init__(self, controles):
        """Cada regulador opera sobre su propio grupo de plantas contiguas."""
        self.controles = list(controles.values())

    def reiniciar(self, n):
        """Separa las memorias de los reguladores antes de cada ensayo."""
        for ctrl in self.controles:
            ctrl.reiniciar(n // len(self.controles))

    def voltaje(self, y, p):
        """Los grupos comparten los limites electricos aunque cambie la friccion."""
        grupos = np.split(y, len(self.controles))
        return np.concatenate([c.voltaje(m, p) for c, m in zip(self.controles, grupos)])


def evaluar(p, controles, ensayo, anchos, etiqueta, tabla, sensibilidad):
    """Mide cambios frente al ancho nominal sin recalcular las ganancias."""
    anchos = np.tile(anchos, len(controles))
    plantas = replace(p, w_suave=anchos)
    condiciones = replace(ensayo, x0=np.tile(ensayo.x0, (len(anchos), 1)))
    t, x, u = simular(plantas, Comparacion(controles), condiciones)
    m = metricas(t, x, u)
    m["w_final_rpm"] = x[-1, :, 2] / RPM
    m["u_final_V"] = u[-1]
    if np.max(m["i_max_A"]) > p.I_max_A + 1e-9:
        raise ValueError(f"Corriente excesiva en {etiqueta}")
    respuestas = {}
    grupos = np.split(np.arange(len(anchos)), len(controles))
    for nombre, indices in zip(controles, grupos):
        j = indices[anchos[indices] == p.w_suave].item()
        respuestas[nombre] = t, x[:, j:j+1], u[:, j:j+1]
        tabla.append(fila_csv(f"{etiqueta}_{nombre}", m, j))
        if len(indices) > 1:
            for k in indices:
                sensibilidad.append({
                    "caso": etiqueta, "controlador": nombre, "ancho_rad_s": anchos[k],
                    "ITAE": m["ITAE"][k], "delta_ITAE_pct": 100 * (m["ITAE"][k] / m["ITAE"][j] - 1),
                    "w_final_rpm": m["w_final_rpm"][k],
                    "delta_rpm": m["w_final_rpm"][k] - m["w_final_rpm"][j],
                })
    return respuestas


def banco_motor(p):
    """Contrasta la ficha a tension nominal y la salida alcanzable con el ESCON."""
    catalogo_rpm = 6700
    filas = []
    for tension in [ALIMENTACION_V, p.V_max]:
        w = velocidad_vacio(replace(p, V_max=tension))
        filas.append({"V": tension, "ideal_rad_s": tension / p.K_t, "simulada_rpm": w / RPM,
                      "catalogo_24V_rpm": catalogo_rpm, "error_pct": 100 * (w / RPM / catalogo_rpm - 1)})
    guardar_csv("velocidad_vacio.csv", filas)


def entrega2(p, controles, casos):
    """Usa las mismas muestras de sensor en cada caso y en los tres simuladores."""
    banco_motor(p)
    t = np.arange(round(SESGO.duracion_s / TS) + 1) * TS
    errores = errores_sensores(np.random.default_rng(42), len(t))
    np.savetxt(RESULTADOS / "errores_sensores.csv", np.column_stack((t, errores)), delimiter=",",
               header="t,theta,giro,w,i", comments="")
    nominal = replace(GOLPE, golpe=False)
    tabla, sensibilidad = [], []
    for nombre, escenario in [("E1", nominal), ("E3", SESGO), ("E2", GOLPE),
                              ("E8_1", replace(nominal, retardo=1)), ("E8_2", replace(nominal, retardo=2))]:
        ensayo = replace(escenario, sensores=True, errores=errores)
        anchos = [0.01, p.w_suave, 1.0] if nombre in ("E1", "E3") else [p.w_suave]
        respuestas = evaluar(p, controles, ensayo, anchos, nombre, tabla, sensibilidad)
        if nombre in ("E2", "E3"):
            figura = "comparacion" if nombre == "E2" else "sesgo"
            graficar_respuestas(f"fig_a2_{figura}.png", respuestas)
        for ctrl, datos in respuestas.items():
            if not nombre.startswith("E8") or ctrl == "LQI":
                casos[f"{nombre}_{ctrl.lower()}"] = datos
        print(nombre, "completado")
    guardar_csv("sensibilidad_coulomb.csv", sensibilidad)
    guardar_csv("metricas_a2.csv", tabla)
    guardar_csv("actuador_a2.csv", [{
        "V_max_V": p.V_max, "I_max_A": p.I_max_A, "I_nominal_motor_A": I_NOMINAL_MOTOR_A,
        "theta_max_deg": round(float(p.theta_max_rad / DEG), 5),
    }])


def main():
    """Conserva el A1 y redimensiona los reguladores de estado para el puente del A2."""
    p = Parametros()
    p1 = p.avance1()
    pid, lqr, lqi = PID(p1), LQR(p), LQI(p)
    controles = {"PID": pid, "LQR": lqr, "Rueda": PIDRueda(p1), "LQI": lqi}
    casos = {"a1_pid": entrega1(p1, pid)}
    entrega2(p, controles, casos)
    exportar_validacion(casos, pid, lqr, lqi)
    resumen, itae = montecarlo(p, controles)
    guardar_csv("montecarlo_a2.csv", resumen)
    graficar_montecarlo(itae)
    for fila in resumen:
        print(fila)


if __name__ == "__main__":
    main()

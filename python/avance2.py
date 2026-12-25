"""Ejecuta el protocolo compartido con la planta y los controladores del repositorio.

Las mediciones NO comparten denominadores si el ensayo termina en caída.
Los índices y esfuerzos de ese caso se integran hasta la última muestra válida.
"""

import argparse
import csv
from dataclasses import replace
from pathlib import Path

import numpy as np

from control import LQI, LQR, PID, PIDRueda
from metricas_avance2 import final_en_banda, medidas
from modelo import DEG, I_NOMINAL_MOTOR_A, I_PICO_A, RPM, TS, Parametros
from simulacion import DURACION_GOLPE_S, INICIO_GOLPE_S, Escenario, simular

SALIDA = Path(__file__).resolve().parents[1] / "resultados" / "avance2"
P = Parametros()
LIMITE_CONTINUO_A = 5.0
LIMITES_A = (I_NOMINAL_MOTOR_A, LIMITE_CONTINUO_A, I_PICO_A)
X5 = (5 * DEG, 0.0, 0.0, 0.0)
X0 = (0.0, 0.0, 0.0, 0.0)
GOLPES = tuple(np.arange(1.5, 26.0, 1.0))
SEMILLA_MUESTRA = 195
SEMILLA_IMU = 2026
N_MONTE_CARLO = 500


def reguladores():
    """Fija las ganancias en el modelo de diseño para todos los ensayos."""
    return {"PID": PID(P), "PID-rueda": PIDRueda(P), "LQR": LQR(P), "LQI": LQI(P)}


def csv_en(carpeta, nombre, filas):
    carpeta.mkdir(parents=True, exist_ok=True)
    with (carpeta / (nombre + ".csv")).open("w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=list(filas[0]))
        writer.writeheader()
        writer.writerows(filas)


def verificar_limites(tr, planta):
    """Comprueba muestras válidas del bus y de la corriente de cada corrida."""
    t, x, u = tr
    assert np.all(np.isfinite(x)) and np.all(np.isfinite(u))
    assert np.all(np.max(abs(u), axis=0) <= planta.V_max + 1e-9)
    assert np.all(np.max(abs(x[..., 3]), axis=0) <= planta.I_max_A + 1e-7)


def corrida(planta, control, caso, *, subpasos=None):
    opciones = {} if subpasos is None else {"subpasos": subpasos}
    tr = simular(planta, control, caso, **opciones)
    verificar_limites(tr, planta)
    return tr


def curva(tr, identificacion):
    """Retiene una muestra cada 10 ms y la primera muestra de caída."""
    t, x, u = tr
    x = x[:, 0]
    caidas = np.flatnonzero(abs(x[:, 0]) >= np.pi / 4)
    ultimo = int(caidas[0]) if caidas.size else len(t)-1
    idx = sorted(set(range(0, ultimo+1, 5)) | {ultimo})
    return [
        {**identificacion, "t_s": t[k], "theta_deg": x[k,0]/DEG,
         "w_rpm": x[k,2]/RPM, "i_A": x[k,3], "u_V": u[k,0]}
        for k in idx
    ]


def ensayo_nominal(carpeta):
    print("Nominal: PID histórico y cuatro controladores a 2,36 A, 5 A y 15 A.", flush=True)
    controles = reguladores()
    filas, curvas = [], []
    historico = P.avance1()
    ref = corrida(historico, controles["PID"], Escenario(X5, 3, golpe=True))
    for etapa, a, b, modo in (("inicial", 0, 1.5, "inicio"), ("golpe", 1.5, 3, "golpe")):
        filas.append({"modelo": "Avance 1", "caso": "referencia", "controlador": "PID",
                      "tope_A": "sin tope", "etapa": etapa,
                      **medidas(ref[0], ref[1][:,0], ref[2][:,0], historico,
                                inicio=a, fin=b, tipo=modo)})
    csv_en(carpeta, "referencia_avance1", filas)
    filas = []
    for tope in LIMITES_A:
        planta = replace(P, I_max_A=tope)
        for nombre, ctrl in controles.items():
            for golpe in (False, True):
                escenario = Escenario(X5, 5, golpe=golpe)
                tr = corrida(planta, ctrl, escenario)
                t, x, u = tr
                fisico, vertical = final_en_banda(t, x)
                metadatos = {"controlador": nombre, "tope_A": tope,
                             "caso": "con golpe" if golpe else "sin golpe"}
                etapas = [("completo", 0, 5, "regulacion")]
                if golpe:
                    etapas.extend((("inicial", 0, 1.5, "inicio"), ("golpe", 1.5, 3, "golpe")))
                for etapa, a, b, modo in etapas:
                    filas.append({**metadatos, "etapa": etapa, "recupera": int(fisico[0]),
                                  "vertical": int(vertical[0]),
                                  **medidas(t, x[:,0], u[:,0], planta, inicio=a, fin=b, tipo=modo)})
                if golpe:
                    curvas.extend(curva(tr, metadatos))
    csv_en(carpeta, "nominal", filas)
    csv_en(carpeta / "trayectorias", "nominal", curvas)


def malla_frontera(evalua, malla, paso_refinado):
    """Explora toda la malla y refina la primera transición recupera/falla."""
    pasa = evalua(malla)
    falla = np.flatnonzero(~pasa)
    if falla.size and falla[0] > 0:
        inferior, superior = malla[falla[0]-1], malla[falla[0]]
        refine = np.arange(inferior + paso_refinado, superior - paso_refinado/2, paso_refinado)
        if refine.size:
            valores = np.r_[malla, refine]
            estado = np.r_[pasa, evalua(refine)]
            orden = np.argsort(valores)
            malla, pasa = valores[orden], estado[orden]
    falla = np.flatnonzero(~pasa)
    idx = int(falla[0]) if falla.size else len(malla)
    return malla, pasa, {
        "maximo_contiguo": float(malla[idx-1]) if idx else None,
        "primer_fallo": float(malla[idx]) if idx < len(malla) else None,
        "exitos_posteriores": int(np.sum(pasa[idx:])),
        "mayor_valor_evaluado": float(malla[-1]),
    }


def limites_recuperacion(carpeta):
    print("Fronteras: barridos angulares y de impulso.", flush=True)
    controles = reguladores()
    resumen, corridas = [], []
    for tope in (*LIMITES_A, np.inf):
        planta = replace(P, I_max_A=tope)
        etiqueta = tope if np.isfinite(tope) else "solo voltaje"
        print(f"  Tope de corriente: {etiqueta}", flush=True)
        for nombre, ctrl in controles.items():
            def evalua(angulos_deg):
                inicial = np.zeros((len(angulos_deg), 4))
                inicial[:,0] = angulos_deg * DEG
                t, x, _ = corrida(planta, ctrl, Escenario(inicial, 5))
                return final_en_banda(t, x)[0]

            malla, pasa, r = malla_frontera(evalua, np.arange(0,45,0.5), 0.05)
            ref = {"controlador": nombre, "tope_A": etiqueta, "variable": "angulo_deg"}
            resumen.append({**ref, **r})
            corridas.extend({**ref, "valor": a, "recupera": int(e)} for a,e in zip(malla,pasa))
            if not np.isfinite(tope):
                continue

            def evaluar_golpe(impulsos):
                inicial = np.zeros((len(impulsos),4))
                escenario = Escenario(inicial, 5, pulsos_s=(INICIO_GOLPE_S,),
                                      par_pulso_Nm=impulsos/DURACION_GOLPE_S)
                t, x, _ = corrida(planta, ctrl, escenario)
                return final_en_banda(t, x)[0]

            ref = {"controlador": nombre, "tope_A": etiqueta, "variable": "impulso_Nms"}
            malla, pasa, r = malla_frontera(evaluar_golpe, np.linspace(0, .10, 51), .00025)
            resumen.append({**ref, **r})
            corridas.extend({**ref, "valor": a, "recupera": int(e)} for a,e in zip(malla,pasa))
    csv_en(carpeta, "fronteras", resumen)
    csv_en(carpeta, "barridos", corridas)


def escenario_repetido():
    return Escenario(X5, 30.0, pulsos_s=GOLPES)


def golpes_repetidos(carpeta):
    print("Horizonte largo: 25 golpes en 30 s.", flush=True)
    planta = replace(P, I_max_A=LIMITE_CONTINUO_A)
    filas, curvas = [], []
    for nombre, ctrl in reguladores().items():
        tr = corrida(planta, ctrl, escenario_repetido())
        t, x, u = tr
        fisico, vertical = final_en_banda(t,x)
        m = medidas(t, x[:,0], u[:,0], planta)
        fin = m["caida_s"] if m["caida_s"] is not None else t[-1]
        filas.append({"controlador": nombre, "tope_A": LIMITE_CONTINUO_A,
                      "golpes_recibidos": sum(a < fin for a in GOLPES),
                      "recupera": int(fisico[0]), "vertical": int(vertical[0]), **m})
        curvas.extend(curva(tr, {"controlador": nombre, "tope_A": LIMITE_CONTINUO_A}))
    csv_en(carpeta, "golpes_repetidos", filas)
    csv_en(carpeta / "trayectorias", "repetidos", curvas)


def sensibilidad(carpeta):
    print("Sensibilidad: variaciones individuales de planta e IMU.", flush=True)
    p = replace(P, I_max_A=LIMITE_CONTINUO_A)
    caso = Escenario(X5, 12, golpe=True, semilla=SEMILLA_IMU)
    plantas = [
        ("nominal", {}),
        ("solo viscosa", {"tau_c":0.0, "c_d":0.0}),
        ("Coulomb -50%", {"tau_c":p.tau_c*0.5}),
        ("Coulomb +50%", {"tau_c":p.tau_c*1.5}),
        ("suavizado 0,01 rad/s", {"w_suave":0.01}),
        ("suavizado 1 rad/s", {"w_suave":1.0}),
        ("centro de masa -3 mm", {"delta_cm":-0.003}),
        ("centro de masa +3 mm", {"delta_cm":0.003}),
        ("inercia -20%", {"I_cubo":p.I_cubo*0.8, "I_rueda":p.I_rueda*0.8}),
        ("inercia +20%", {"I_cubo":p.I_cubo*1.2, "I_rueda":p.I_rueda*1.2}),
    ]
    variantes = (
        ("sesgo IMU -1°", replace(caso, sesgo_rad=-DEG)),
        ("sesgo IMU +1°", replace(caso, sesgo_rad=DEG)),
        ("ruido y cuantización", replace(caso, sensores=True)),
        ("retardo 2 ms", replace(caso, retardo=1)),
        ("retardo 4 ms", replace(caso, retardo=2)),
    )
    atributos = {k: np.array([d.get(k, getattr(p,k)) for _,d in plantas])
                 for k in {clave for _,d in plantas for clave in d}}
    lote = replace(p, **atributos)
    escenario = replace(caso, x0=np.tile(X5, (len(plantas),1)))
    filas, curvas = [], []
    for nombre, ctrl in reguladores().items():
        t, x, u = corrida(lote, ctrl, escenario)
        for j, (etiqueta, cambios) in enumerate(plantas):
            pp = replace(p, **cambios)
            theta_e = -np.arctan(pp.delta_cm / pp.d)
            fisico, vertical = final_en_banda(t,x[:,j:j+1],theta_e)
            filas.append({"controlador": nombre, "variante": etiqueta, "theta_e_deg": theta_e/DEG,
                          "recupera": int(fisico[0]), "vertical": int(vertical[0]),
                          **medidas(t,x[:,j],u[:,j],pp,theta_e=theta_e)})
        for etiqueta, ensayo in variantes:
            tr = corrida(p, ctrl, ensayo)
            t, x, u = tr
            fisico, vertical = final_en_banda(t,x)
            filas.append({"controlador": nombre, "variante": etiqueta, "theta_e_deg": 0.0,
                          "recupera": int(fisico[0]), "vertical": int(vertical[0]),
                          **medidas(t,x[:,0],u[:,0],p)})
            if etiqueta == "sesgo IMU +1°":
                curvas.extend(curva(tr, {"controlador": nombre, "variante": etiqueta}))
    csv_en(carpeta, "sensibilidad", filas)
    csv_en(carpeta / "trayectorias", "sesgo", curvas)


def wilson(exitos, n):
    """Intervalo binomial de Wilson al 95 % para una proporción."""
    z = 1.959963984540054
    p = exitos/n
    den = 1 + z*z/n
    centro = (p+z*z/(2*n))/den
    semiancho = z*np.sqrt(p*(1-p)/n+z*z/(4*n*n))/den
    inferior = 100*(centro-semiancho) if exitos else 0.0
    superior = 100*(centro+semiancho) if exitos < n else 100.0
    return inferior, superior


def monte_carlo(carpeta, n=N_MONTE_CARLO):
    print(f"Monte Carlo: {n} escenarios pareados por controlador.", flush=True)
    rng = np.random.default_rng(SEMILLA_MUESTRA)
    azar = rng.uniform(-1.0, 1.0, size=(8, n))
    p = replace(P, I_max_A=LIMITE_CONTINUO_A, delta_cm=.003*azar[0],
                I_cubo=P.I_cubo*(1+.20*azar[1]), I_rueda=P.I_rueda*(1+.20*azar[2]),
                tau_c=P.tau_c*(1+.50*azar[3]), R=P.R*(1+.10*azar[4]),
                K_t=P.K_t*(1+.05*azar[5]))
    x0 = np.zeros((n,4))
    x0[:,0] = 5*DEG*azar[6]
    sesgo = .5*DEG*azar[7]
    theta_e = -np.arctan(p.delta_cm/p.d)
    caso = Escenario(x0, 8, golpe=True, sesgo_rad=sesgo, sensores=True, semilla=SEMILLA_IMU)
    filas, resumen, envolvente = [], [], []
    for nombre, ctrl in reguladores().items():
        t, x, u = corrida(p, ctrl, caso)
        recupera, vertical = final_en_banda(t,x,theta_e)
        grupo = []
        for j in range(n):
            grupo.append({"controlador": nombre, "id": j+1,
                          "theta0_deg": x0[j,0]/DEG, "centro_mm": p.delta_cm[j]*1000,
                          "sesgo_deg": sesgo[j]/DEG, "I_cubo_kg_m2":p.I_cubo[j],
                          "I_rueda_kg_m2":p.I_rueda[j], "tau_c_Nm":p.tau_c[j],
                          "R_ohm":p.R[j], "K_t_Nm_A":p.K_t[j],
                          "recupera": int(recupera[j]), "vertical": int(vertical[j]),
                          **medidas(t,x[:,j],u[:,j],replace(P,R=p.R[j],K_t=p.K_t[j],
                                   I_max_A=LIMITE_CONTINUO_A),theta_e=theta_e[j])})
        filas.extend(grupo)
        buenas = [f for f in grupo if f["recupera"]]
        inf, sup = wilson(len(buenas), n)
        resumen.append({"controlador": nombre, "n": n, "recupera": len(buenas),
                        "vertical": int(vertical.sum()),
                        "caidas": sum(f["caida_s"] is not None for f in grupo),
                        "tasa_pct":100*len(buenas)/n, "IC95_inf_pct":inf,"IC95_sup_pct":sup,
                        "i_RMS_sobre_nominal":sum(f["i_RMS_A"]>I_NOMINAL_MOTOR_A for f in grupo),
                        **{f"mediana_{k}":np.median([abs(f[k]) for f in buenas]) if buenas else None
                           for k in ("w_res_rpm", "E_cu_J", "ITAE_rad_s2", "i_RMS_A")}})
        if buenas:
            q = np.percentile((x[::5,recupera,0]-theta_e[recupera])/DEG, [5,50,95], axis=1)
            envolvente.extend({"controlador":nombre, "t_s":tt, "p05_deg":a,"p50_deg":b,"p95_deg":c}
                              for tt,a,b,c in zip(t[::5], *q))
    csv_en(carpeta, "monte_carlo", resumen)
    csv_en(carpeta, "monte_carlo_corridas", filas)
    if envolvente:
        csv_en(carpeta / "trayectorias", "monte_carlo_envolvente", envolvente)


def main():
    grupos = {"nominal": ensayo_nominal, "fronteras": limites_recuperacion,
              "repetidos": golpes_repetidos, "sensibilidad": sensibilidad,
              "monte_carlo": monte_carlo}
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--grupo", choices=grupos, action="append",
                        help="Ejecuta grupos seleccionados. Por defecto ejecuta todos.")
    parser.add_argument("--salida", type=Path, default=SALIDA)
    args = parser.parse_args()
    for nombre in args.grupo or grupos:
        grupos[nombre](args.salida)


if __name__ == "__main__":
    main()

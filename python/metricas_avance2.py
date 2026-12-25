"""Indicadores y criterios del protocolo integrado del Avance 2."""

import numpy as np

from modelo import ANGULO_CAIDA, DEG, RPM

BANDA_DEG = 0.5
VENTANA_S = 1.0


def final_en_banda(t, x, equilibrio_rad=0):
    """Evalúa apoyo y permanencia en la banda física y geométrica."""
    sin_caida = np.max(np.abs(x[..., 0]), axis=0) < ANGULO_CAIDA
    angulo = x[t >= t[-1] - VENTANA_S - 1e-12, :, 0]
    fisico = np.max(np.abs(angulo - equilibrio_rad), axis=0) <= BANDA_DEG * DEG
    vertical = np.max(np.abs(angulo), axis=0) <= BANDA_DEG * DEG
    return sin_caida & fisico, sin_caida & vertical


def tiempo_banda(t, error, terminado):
    """Primera muestra de la permanencia final, con al menos 0,1 s en banda."""
    fuera = np.flatnonzero(np.abs(error) > BANDA_DEG * DEG)
    idx = fuera[-1] + 1 if fuera.size else 0
    if terminado and idx < len(t) and t[-1] - t[idx] >= 0.1 - 1e-12:
        return float(t[idx])
    return None


def recuperacion_10_90(t, error):
    """Tiempo entre el 10 y 90 % de la corrección de una desviación inicial."""
    if abs(error[0]) < BANDA_DEG * DEG:
        return None
    dentro = np.abs(error) / abs(error[0])
    pasa_10 = np.flatnonzero(dentro <= 0.9)
    pasa_90 = np.flatnonzero(dentro <= 0.1)
    if pasa_10.size and pasa_90.size:
        return float(t[pasa_90[0]] - t[pasa_10[0]])
    return None


def medidas(t, x, u, p, *, inicio=0.0, fin=None, theta_e=0.0, tipo="regulacion"):
    """Mide una trayectoria hasta la primera caída y conserva la etapa solicitada."""
    if fin is None:
        fin = t[-1]
    caidas = np.flatnonzero(np.abs(x[:, 0]) >= ANGULO_CAIDA)
    caida_s = float(t[caidas[0]]) if caidas.size else None
    fin_efectivo = min(fin, caida_s) if caida_s is not None else fin
    valido = (t >= inicio - 1e-12) & (t <= fin_efectivo + 1e-12)
    terminado = caida_s is None or caida_s > fin
    columnas = (
        "theta_min_deg", "theta_max_deg", "theta_extrema_deg", "tr_s", "ts_s", "entrada_banda_s",
        "Mp_deg", "Mp_pct", "MSE_rad2", "IAE_rad_s", "ISE_rad2_s", "ITAE_rad_s2",
        "u_max_V", "u_RMS_V", "i_max_A", "i_RMS_A", "E_cu_J",
        "w_max_rpm", "w_res_rpm", "w_fin_rpm", "sin_margen_s",
    )
    base = {"hasta_s": fin_efectivo, "caida_s": caida_s, "completo": int(terminado)}
    if np.count_nonzero(valido) < 2:
        return {**base, **dict.fromkeys(columnas)}
    t, x, u = t[valido], x[valido], u[valido]
    theta, w, i = x[:, 0], x[:, 2], x[:, 3]
    error = theta - theta_e
    duracion = t[-1] - t[0]
    entrada = tiempo_banda(t, error, terminado)
    i2 = np.trapezoid(i**2, t)
    u2 = np.trapezoid(u**2, t)
    pos = int(np.argmax(np.abs(theta)))
    extremo = theta[pos]
    if tipo == "inicio":
        extremo = theta.min() if error[0] > 0 else theta.max()
    mp = max(0.0, np.max(-np.sign(error[0]) * error)) if tipo == "inicio" else np.max(np.abs(error))
    margen = p.V_max - abs(p.K_t * w)
    alcanza = np.flatnonzero(margen <= p.R * p.I_max_A) if np.isfinite(p.I_max_A) else ()
    final = t >= t[-1] - VENTANA_S - 1e-12
    return {
        **base,
        "theta_min_deg": theta.min() / DEG,
        "theta_max_deg": theta.max() / DEG,
        "theta_extrema_deg": extremo / DEG,
        "tr_s": recuperacion_10_90(t, error) if tipo == "inicio" else None,
        "ts_s": entrada - t[0] if entrada is not None else None,
        "entrada_banda_s": entrada,
        "Mp_deg": mp / DEG,
        "Mp_pct": 100 * mp / abs(error[0]) if tipo == "inicio" and abs(error[0]) >= BANDA_DEG * DEG else None,
        "MSE_rad2": np.mean(error[final]**2) if terminado and duracion >= VENTANA_S - 1e-12 else None,
        "IAE_rad_s": np.trapezoid(abs(error), t),
        "ISE_rad2_s": np.trapezoid(error**2, t),
        "ITAE_rad_s2": np.trapezoid((t-t[0]) * abs(error), t),
        "u_max_V": np.max(abs(u)),
        "u_RMS_V": np.sqrt(u2/duracion),
        "i_max_A": np.max(abs(i)),
        "i_RMS_A": np.sqrt(i2/duracion),
        "E_cu_J": p.R * i2,
        "w_max_rpm": np.max(abs(w)) / RPM,
        "w_res_rpm": w[-1]/RPM if terminado else None,
        "w_fin_rpm": w[-1]/RPM,
        "sin_margen_s": float(t[alcanza[0]]) if len(alcanza) else None,
    }

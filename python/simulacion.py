"""Simulacion de referencia para contrastar MATLAB y Simulink con el mismo paso RK4."""

from collections import deque
from dataclasses import dataclass, replace

import numpy as np
from scipy import linalg

from modelo import ANGULO_CAIDA, DEG, RPM, SUBPASOS, TS, I_PICO_A, I_NOMINAL_MOTOR_A, actuador, derivadas

# Pulso lateral de 0,01 N m s despues del transitorio inicial del A1.
INICIO_GOLPE_S = 1.5
DURACION_GOLPE_S = 0.02
TORQUE_GOLPE_NM = 0.5
RUIDO_RAD = 0.05 * DEG  # Desviacion supuesta para comparar controladores con la misma IMU.

# Hipotesis y hojas de datos en docs/fuentes.md.
SESGO_GIRO = 0.05 * DEG  # Residuo tras calibrar el cero.
SIGMAS = np.array([RUIDO_RAD, 0.0038 * DEG * np.sqrt(100), 0.05, 0.01])
PASOS_SENSOR = np.array([2 * np.pi / (4 * 2048 * TS), 2 * I_PICO_A / 4096])


def errores_sensores(rng, n):
    """El giroscopio conserva un sesgo aun cuando el angulo sea insesgado."""
    return rng.normal(size=(n, 4)) * SIGMAS + [0, SESGO_GIRO, 0, 0]


def medir(x, errores):
    """Redondea encoder y ADC al mas proximo, con empates alejandose de cero como en MATLAB."""
    y = x + errores
    unidades = y[:, 2:] / PASOS_SENSOR
    y[:, 2:] = np.sign(unidades) * np.floor(np.abs(unidades) + 0.5) * PASOS_SENSOR
    return y


# El establecimiento exige mayor precision que el criterio de recuperacion.
BANDA_ESTABLECIMIENTO_RAD = 0.5 * DEG
UMBRAL_EXITO_RAD = 1.0 * DEG
VENTANA_FINAL_S = 1.0  # Exige permanencia en la banda para descartar cruces fugaces.
PISO_SOBREPASO_RAD = 1e-9  # Evita dividir por cero en ensayos que parten de la vertical.
DURACION_MONTECARLO_S = 5.0  # Incluye el transitorio y permite observar caidas tardias por sesgo.

# Hipotesis del ensayo de sensibilidad original, sin mediciones de un prototipo.
DISPERSION_RELATIVA = {
    "m_cubo": 0.10, "I_cubo": 0.10, "I_rueda": 0.10,
    "K_t": 0.05, "R": 0.10, "tau_c": 0.50,
}
INCLINACION_MAX_GRADOS = 8.0
SIGMA_SESGO_GRADOS = 0.5


@dataclass(frozen=True)
class Escenario:
    """Agrupa las condiciones compartidas por los controladores de un ensayo."""

    x0: tuple | list | np.ndarray
    duracion_s: float
    golpe: bool = False
    sesgo_rad: float | np.ndarray = 0.0
    sensores: bool = False
    errores: np.ndarray | None = None
    retardo: int = 0
    semilla: int = 0
    pulsos_s: tuple[float, ...] = ()
    par_pulso_Nm: float | np.ndarray = TORQUE_GOLPE_NM

    def torque(self, t):
        """El intervalo semiabierto evita contar dos veces el extremo del golpe."""
        if self.golpe and INICIO_GOLPE_S <= t < INICIO_GOLPE_S + DURACION_GOLPE_S:
            return TORQUE_GOLPE_NM
        # Asigna cada extremo a una sola fase aunque RK4 lo represente con redondeos distintos.
        t_pulso = t + 1e-12
        if any(inicio <= t_pulso < inicio + DURACION_GOLPE_S for inicio in self.pulsos_s):
            return self.par_pulso_Nm
        return 0.0


def paso_rk4(x, h, f):
    """Usa el mismo esquema que ode4 de Simulink para comparar trayectorias."""
    k1 = f(x, 0)
    k2 = f(x + h / 2 * k1, h / 2)
    k3 = f(x + h / 2 * k2, h / 2)
    k4 = f(x + h * k3, h)
    return x + h / 6 * (k1 + 2 * k2 + 2 * k3 + k4)


def simular(p, ctrl, escenario, *, subpasos=SUBPASOS):
    """Integra simultaneamente las corridas con orden retenida entre muestras."""
    x = np.atleast_2d(np.asarray(escenario.x0, float)).copy()
    n, pasos, h = len(x), round(escenario.duracion_s / TS), TS / subpasos
    rng = np.random.default_rng(escenario.semilla)
    t = np.arange(pasos + 1) * TS
    X = np.empty((pasos + 1, n, 4))
    U = np.zeros((pasos + 1, n))
    X[0] = x
    cola = deque(np.zeros(n) for _ in range(escenario.retardo))
    ctrl.reiniciar(n)
    for k in range(pasos):
        y = x.copy()
        y[:, 0] += escenario.sesgo_rad
        if escenario.sensores:
            ruido = escenario.errores[k] if escenario.errores is not None else errores_sensores(rng, n)
            y = medir(y, ruido)
        cola.append(ctrl.voltaje(y, p))
        orden = cola.popleft()
        U[k] = actuador(orden, x[:, 2], p)

        # Tras apoyar una cara se conserva la muestra de caida para medir el fracaso.
        caido = np.abs(x[:, 0]) > ANGULO_CAIDA
        for j in range(subpasos):
            inicio = t[k] + j * h
            siguiente = paso_rk4(x, h, lambda xx, s: derivadas(xx, orden, p, escenario.torque(inicio + s)))
            x = np.where(caido[:, None], x, siguiente)
        X[k + 1] = x
    if pasos:
        U[-1] = U[-2]
    return t, X, U


def lazo_abierto(p, A):
    """Compara la caida libre con la aproximacion lineal desde un grado."""
    t = np.arange(0, 0.6, 1e-3)
    x0 = np.array([DEG, 0, 0, 0])
    estados = [x0]
    for _ in t[1:]:
        estados.append(paso_rk4(estados[-1], t[1], lambda x, s: derivadas(x, 0, p)))
    lineal = np.array([linalg.expm(A * tk) @ x0 for tk in t])
    return t, np.array(estados), lineal


def corriente_rms(x):
    """Cuenta la primera muestra de caida una sola vez y descarta la cola congelada."""
    activas = np.ones(x.shape[:2], dtype=bool)
    activas[1:] = np.logical_and.accumulate(np.abs(x[:-1, :, 0]) < ANGULO_CAIDA, axis=0)
    return np.sqrt(np.mean(x[..., 3] ** 2, axis=0, where=activas))


def metricas(t, x, u):
    """Metricas de regulacion de theta por corrida, tiempos, sobrepaso, integrales y esfuerzo."""
    theta, dt = x[..., 0], t[1] - t[0]
    a = np.abs(theta)
    fuera = a > BANDA_ESTABLECIMIENTO_RAD
    # Convencion del A1: ultima muestra fuera de banda, cero si nunca salio.
    ultima_fuera = len(t) - 1 - np.argmax(fuera[::-1], axis=0)
    ts = np.where(fuera.any(axis=0), t[ultima_fuera], 0.0)
    th0 = theta[0]
    cruza = lambda frac: np.argmax(a <= frac * np.abs(th0), 0) * dt
    final = t >= t[-1] - VENTANA_FINAL_S
    amplitud = np.maximum(np.abs(th0), PISO_SOBREPASO_RAD)
    return {
        "tr_s": cruza(0.1) - cruza(0.9),
        "ts_s": ts,
        "Mp_pct": 100 * np.maximum(0, -np.sign(th0) * theta).max(0) / amplitud,
        "IAE": a.sum(0) * dt,
        "ISE": (theta ** 2).sum(0) * dt,
        "ITAE": (t[:, None] * a).sum(0) * dt,
        "MSE_ss": (theta[final] ** 2).mean(0),
        "VRMS_V": np.sqrt((u ** 2).mean(0)),
        "w_max_rpm": np.abs(x[..., 2]).max(0) / RPM,
        "i_rms_A": corriente_rms(x),
        "i_max_A": np.abs(x[..., 3]).max(0),
        "exito": (a.max(0) < ANGULO_CAIDA) & (a[final].max(0) < UMBRAL_EXITO_RAD),
    }


def muestra_montecarlo(p, n):
    """Conserva el orden de sorteos del A1 para comparar con los CSV originales."""
    rng = np.random.default_rng(1)
    parametros = {
        nombre: getattr(p, nombre) * (1 + margen * rng.uniform(-1, 1, n))
        for nombre, margen in DISPERSION_RELATIVA.items()
    }
    x0 = np.zeros((n, 4))
    x0[:, 0] = rng.uniform(-INCLINACION_MAX_GRADOS, INCLINACION_MAX_GRADOS, n) * DEG
    sesgo = rng.normal(0, SIGMA_SESGO_GRADOS, n) * DEG
    return replace(p, **parametros), Escenario(
        x0, DURACION_MONTECARLO_S, sesgo_rad=sesgo, sensores=True, semilla=2
    )


def montecarlo(p, controladores, n=200):
    """Compara la tasa de exito global y las medianas de las corridas recuperadas."""
    plantas, escenario = muestra_montecarlo(p, n)
    resumen, itae = [], {}
    for nombre, ctrl in controladores.items():
        m = metricas(*simular(plantas, ctrl, escenario))
        exito = m["exito"]
        itae[nombre] = m["ITAE"][exito]
        medianas = {f"{k}_mediana": round(float(np.median(v[exito])), 5) if exito.any() else np.nan
                    for k, v in m.items() if k != "exito"}
        # El chequeo termico y el pico incluyen tambien las corridas que terminaron en caida.
        resumen.append({
            "controlador": nombre,
            "tasa_exito_pct": round(100 * float(exito.mean()), 1),
            "pico_global_A": round(float(m["i_max_A"].max()), 8),
            "corridas_sobre_nominal": int(np.count_nonzero(m["i_rms_A"] > I_NOMINAL_MOTOR_A)),
            **medianas,
        })
    return resumen, itae

"""Modelo de referencia para contrastar la planta de MATLAB y Simulink.
Estado [theta, theta_dot, w, i] en rad, rad/s, rad/s y A. Entrada en V.
"""

from dataclasses import dataclass, replace

import numpy as np
from scipy import linalg

PIVOTE_ROUTH = 1e-12  # Epsilon positivo para evitar division por un pivote nulo.
# ESCON 50/5 y EC 45 flat 251601, ver docs/fuentes.md, limites del actuador.
ALIMENTACION_V = 24.0
FACTOR_SALIDA_ESCON = 0.98
I_NOMINAL_MOTOR_A = 2.36  # Referencia termica continua, distinta del pico del driver.
I_PICO_A = 15.0
G = 9.81
TS = 2e-3             # periodo de muestreo del controlador [s]
SUBPASOS = 10         # pasos RK4 por periodo: h = 0,2 ms, bajo la constante electrica L/R = 0,59 ms
ANGULO_CAIDA = np.pi / 4   # a 45 grados el cubo apoya una cara y el modelo deja de valer
W_SUAVE = 0.1         # rad/s, ancho de la regularizacion tanh del signo en la friccion de Coulomb
DEG, RPM = np.pi / 180, 2 * np.pi / 60


@dataclass(frozen=True)
class Parametros:
    """Parametros fisicos. Cubo: Bobrow et al. 2020, Tab. I y II. Motor: maxon EC 45 flat 251601 (24 V)."""
    lado: float = 0.15            # m
    m_cubo: float = 0.70          # kg, estructura sin rueda
    m_rueda: float = 0.15         # kg
    I_cubo: float = 3.75e-3       # kg m2, estructura respecto de su centro de masa
    I_rueda: float = 1.25e-4      # kg m2, rueda respecto de su eje
    tau_c: float = 2.46e-3        # N m, friccion de Coulomb del rodamiento de la rueda
    b_w: float = 1.06e-5          # N m s/rad, friccion viscosa
    c_d: float = 1.70e-8          # N m s2/rad2, arrastre aerodinamico
    R: float = 0.978              # ohm, fase a fase
    L: float = 0.573e-3           # H
    K_t: float = 33.5e-3          # N m/A, igual a K_e en unidades SI
    V_max: float = FACTOR_SALIDA_ESCON * ALIMENTACION_V
    w_suave: float = W_SUAVE
    I_max_A: float = I_PICO_A         # Pico del ESCON durante menos de 20 s (docs/fuentes.md).
    delta_cm: float = 0.0      # m, desplazamiento transversal del centro de masa

    @property
    def d(self):
        """Distancia de la arista de apoyo al centro de masa [m]."""
        return self.lado * np.sqrt(2) / 2

    @property
    def M_grav(self):
        """Coeficiente del torque gravitacional m g d [N m]."""
        return (self.m_cubo + self.m_rueda) * G * self.d

    @property
    def I_barra(self):
        """Inercia efectiva respecto de la arista, sin la rueda girando [kg m2]."""
        return self.I_cubo + (self.m_cubo + self.m_rueda) * (self.d ** 2 + self.delta_cm ** 2)

    @property
    def theta_max_rad(self):
        """Igualdad instantanea de torques en reposo, sin garantizar recuperacion dinamica."""
        corriente = np.minimum(self.I_max_A, self.V_max / self.R)
        return np.arcsin(np.minimum(1, self.K_t * corriente / self.M_grav))

    def avance1(self):
        """Conserva la planta viscosa y la fuente ideal del A1 para verificar la referencia."""
        return replace(self, tau_c=0.0, c_d=0.0, V_max=ALIMENTACION_V, I_max_A=np.inf)


def actuador(orden_V, w, p):
    """Acota u - K_e w a R I_max antes de aplicar el limite de salida del puente."""
    fem = p.K_t * w
    margen = p.R * p.I_max_A
    u = np.minimum(np.maximum(orden_V, fem - margen), fem + margen)
    return np.minimum(np.maximum(u, -p.V_max), p.V_max)


def friccion(w, p):
    """Torque de friccion de la rueda: Coulomb regularizado + viscoso + arrastre (Bobrow, ec. 36)."""
    return p.tau_c * np.tanh(w / p.w_suave) + p.b_w * w + p.c_d * w * np.abs(w)


def derivadas(x, u, p, tau_d=0.0):
    """Ecuaciones de Euler-Lagrange del cubo con rueda y motor DC. x tiene forma (..., 4)."""
    theta, theta_dot, w, i = np.moveaxis(x, -1, 0)
    tau_m, tau_f = p.K_t * i, friccion(w, p)
    gravedad = p.M_grav * np.sin(theta) + (p.m_cubo + p.m_rueda) * G * p.delta_cm * np.cos(theta)
    theta_dd = (gravedad - tau_m + tau_f + tau_d) / p.I_barra
    w_dot = (tau_m - tau_f) / p.I_rueda - theta_dd
    # El puente responde al giro instantaneo incluso entre muestras del controlador.
    i_dot = (actuador(u, w, p) - p.R * i - p.K_t * w) / p.L
    return np.stack([theta_dot, theta_dd, w_dot, i_dot], axis=-1)


def linealizar(p, eps=1e-6):
    """Jacobianos A, B en el equilibrio vertical x = 0, u = 0, por diferencias centrales."""
    columnas = lambda f, n: np.column_stack([(f(e * eps) - f(-e * eps)) / (2 * eps) for e in np.eye(n)])
    A = columnas(lambda dx: derivadas(dx, 0.0, p), 4)
    B = columnas(lambda du: derivadas(np.zeros(4), du[0], p), 1)
    return A, B


def discretizar(A, B, Ts=TS):
    """Equivalente discreto con retenedor de orden cero (exponencial de la matriz aumentada)."""
    n, m = B.shape
    E = linalg.expm(np.block([[A, B], [np.zeros((m, n + m))]]) * Ts)
    return E[:n, :n], E[:n, n:]


def routh(coef):
    """Primera columna de la tabla de Routh-Hurwitz del polinomio de coeficientes descendentes."""
    coef = np.asarray(coef, float) / coef[0]
    n = len(coef)
    tabla = np.zeros((n, (n + 1) // 2))
    tabla[0, :len(coef[::2])], tabla[1, :len(coef[1::2])] = coef[::2], coef[1::2]
    for f in range(2, n):
        piv = tabla[f - 1, 0] if tabla[f - 1, 0] != 0 else PIVOTE_ROUTH
        tabla[f, :-1] = (piv * tabla[f - 2, 1:] - tabla[f - 2, 0] * tabla[f - 1, 1:]) / piv
    return tabla[:, 0]


def velocidad_vacio(p):
    """Integra el motor con cubo bloqueado hasta que la fuerza contraelectromotriz compensa al puente."""
    from scipy.integrate import solve_ivp

    def motor(t, estado):
        """El bloqueo elimina la aceleracion de la base del balance de la rueda."""
        w, i = estado
        u = actuador(p.V_max, w, p)
        return [(p.K_t * i - friccion(w, p)) / p.I_rueda, (u - p.R * i - p.K_t * w) / p.L]

    ensayo = solve_ivp(motor, (0, 2), [0, 0], method="Radau", rtol=1e-9, atol=1e-11)
    if not ensayo.success:
        raise RuntimeError(ensayo.message)
    return ensayo.y[0, -1]

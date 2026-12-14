"""Cubo de reaccion (Cubli de un eje): modelo, linealizacion, control PID/LQR y simulacion.

Uso:   python cubo.py          genera figuras en informe/figuras y metricas en resultados/
       pytest test_cubo.py     verifica modelo, linealizacion y controladores
Convencion: theta = inclinacion del cubo respecto de la vertical sobre la arista [rad];
w = velocidad de la rueda relativa al cubo [rad/s]; i = corriente del motor [A]; u = voltaje [V].
Estado x = [theta, theta_dot, w, i]. Fuentes de cada parametro en docs/fuentes.md.
"""
from dataclasses import dataclass, replace
from pathlib import Path
import csv
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from scipy import linalg

RAIZ = Path(__file__).resolve().parents[1]
FIGURAS, RESULTADOS = RAIZ / "informe" / "figuras", RAIZ / "resultados"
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
    V_max: float = 24.0           # V, tension nominal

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
        return self.I_cubo + (self.m_cubo + self.m_rueda) * self.d ** 2

    def sin_friccion_seca(self):
        """Variante del Avance 1: solo friccion viscosa."""
        return replace(self, tau_c=0.0, c_d=0.0)


def friccion(w, p):
    """Torque de friccion de la rueda: Coulomb regularizado + viscoso + arrastre (Bobrow, ec. 36)."""
    return p.tau_c * np.tanh(w / W_SUAVE) + p.b_w * w + p.c_d * w * np.abs(w)


def derivadas(x, u, p, tau_d=0.0):
    """Ecuaciones de Euler-Lagrange del cubo con rueda y motor DC. x tiene forma (..., 4)."""
    theta, theta_dot, w, i = np.moveaxis(x, -1, 0)
    tau_m, tau_f = p.K_t * i, friccion(w, p)
    theta_dd = (p.M_grav * np.sin(theta) - tau_m + tau_f + tau_d) / p.I_barra
    w_dot = (tau_m - tau_f) / p.I_rueda - theta_dd
    i_dot = (u - p.R * i - p.K_t * w) / p.L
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
        piv = tabla[f - 1, 0] if tabla[f - 1, 0] != 0 else 1e-12
        tabla[f, :-1] = (piv * tabla[f - 2, 1:] - tabla[f - 2, 0] * tabla[f - 1, 1:]) / piv
    return tabla[:, 0]


class PID:
    """PID sobre theta con derivada medida por giroscopio y antienrollamiento por integracion condicional.
    Calcula un torque deseado y lo convierte a voltaje con u = (R/K_t) tau (motor como fuente de torque)."""

    def __init__(self, Kp, Ki, Kd, p, Ts=TS):
        self.Kp, self.Ki, self.Kd, self.p, self.Ts = Kp, Ki, Kd, p, Ts

    @classmethod
    def por_asignacion_de_polos(cls, p, wn, zeta, p3):
        """Iguala I s^3 + Kd s^2 + (Kp - Mg) s + Ki con I (s + p3)(s^2 + 2 zeta wn s + wn^2)."""
        I, M = p.I_barra, p.M_grav
        return cls(M + I * (wn ** 2 + 2 * zeta * wn * p3), I * p3 * wn ** 2, I * (p3 + 2 * zeta * wn), p)

    def reiniciar(self, n):
        self.integral = np.zeros(n)

    def voltaje(self, y):
        theta, theta_dot = y[:, 0], y[:, 1]
        u = self._a_voltaje(self.Kp * theta + self.Ki * (self.integral + theta * self.Ts) + self.Kd * theta_dot)
        no_satura = np.abs(u) < self.p.V_max
        self.integral += np.where(no_satura, theta * self.Ts, 0.0)
        return u

    def _a_voltaje(self, tau):
        return self.p.R / self.p.K_t * tau

    def matriz_lazo_cerrado(self, A, B):
        """Matriz del lazo cerrado lineal con el integrador como quinto estado."""
        k = self._a_voltaje(np.array([self.Kp, self.Kd, 0, 0]))
        return np.block([[A + B @ k[None], B * self._a_voltaje(self.Ki)], [np.eye(1, 4), np.zeros((1, 1))]])


class LQR:
    """Realimentacion de los cuatro estados u = -K x, con K del LQR discreto y pesos por regla de Bryson."""

    def __init__(self, p, maximos_estado, Ts=TS):
        A, B = linealizar(p)
        Ad, Bd = discretizar(A, B, Ts)
        Q, R = np.diag(1 / np.asarray(maximos_estado) ** 2), np.array([[1 / p.V_max ** 2]])
        P = linalg.solve_discrete_are(Ad, Bd, Q, R)
        self.K = np.linalg.solve(R + Bd.T @ P @ Bd, Bd.T @ P @ Ad)
        self.Ad, self.Bd = Ad, Bd

    def reiniciar(self, n):
        pass

    def voltaje(self, y):
        return -y @ self.K[0]


def simular(p, ctrl, x0, t_final, tau_d=lambda t: 0.0, sesgo=0.0, ruido_std=0.0, semilla=0, Ts=TS):
    """Integra el modelo no lineal en lote (n condiciones a la vez) con control digital y RK4.
    sesgo y ruido_std se suman a la medicion de theta. Devuelve t [k], x [k, n, 4] y u [k, n]."""
    x = np.atleast_2d(np.asarray(x0, float)).copy()
    n, pasos, h = x.shape[0], int(round(t_final / Ts)), Ts / SUBPASOS
    rng = np.random.default_rng(semilla)
    t, X, U = np.arange(pasos + 1) * Ts, np.empty((pasos + 1, n, 4)), np.zeros((pasos + 1, n))
    X[0] = x
    ctrl.reiniciar(n)
    for k in range(pasos):
        y = x.copy()
        y[:, 0] += sesgo + ruido_std * rng.standard_normal(n)
        U[k] = u = np.clip(ctrl.voltaje(y), -p.V_max, p.V_max)
        caido = np.abs(x[:, 0]) > ANGULO_CAIDA
        for j in range(SUBPASOS):
            f = lambda xx, s: derivadas(xx, u, p, tau_d(t[k] + j * h + s))
            k1 = f(x, 0); k2 = f(x + h / 2 * k1, h / 2); k3 = f(x + h / 2 * k2, h / 2); k4 = f(x + h * k3, h)
            x = np.where(caido[:, None], x, x + h / 6 * (k1 + 2 * k2 + 2 * k3 + k4))
        X[k + 1] = x
    U[-1] = U[-2]
    return t, X, U


def metricas(t, x, u, banda=0.5 * DEG, ventana_final=1.0):
    """Metricas de regulacion de theta hacia 0 para cada corrida: tiempos, sobrepaso, integrales y esfuerzo."""
    theta, dt = x[..., 0], t[1] - t[0]
    a = np.abs(theta)
    fuera = a > banda
    ts = np.where(fuera.any(0), t[np.where(fuera.any(0), len(t) - 1 - np.argmax(fuera[::-1], 0), 0)], 0.0)
    th0 = theta[0]
    cruza = lambda frac: np.argmax(a <= frac * np.abs(th0), 0) * dt
    final = t >= t[-1] - ventana_final
    return {
        "tr_s": cruza(0.1) - cruza(0.9),
        "ts_s": ts,
        "Mp_pct": 100 * np.maximum(0, -np.sign(th0) * theta).max(0) / np.maximum(np.abs(th0), 1e-9),
        "IAE": a.sum(0) * dt,
        "ISE": (theta ** 2).sum(0) * dt,
        "ITAE": (t[:, None] * a).sum(0) * dt,
        "MSE_ss": (theta[final] ** 2).mean(0),
        "VRMS_V": np.sqrt((u ** 2).mean(0)),
        "w_max_rpm": np.abs(x[..., 2]).max(0) / RPM,
        "i_max_A": np.abs(x[..., 3]).max(0),
        "exito": (a.max(0) < ANGULO_CAIDA) & (np.abs(theta[final]).max(0) < 1 * DEG),
    }


def guardar_csv(nombre, filas):
    """Escribe una lista de diccionarios en resultados/<nombre>."""
    RESULTADOS.mkdir(exist_ok=True)
    with open(RESULTADOS / nombre, "w", newline="", encoding="utf-8") as f:
        escritor = csv.DictWriter(f, fieldnames=list(filas[0]))
        escritor.writeheader()
        escritor.writerows(filas)


def fila(etiqueta, m, j=0):
    """Extrae la corrida j de un diccionario de metricas, redondeado para las tablas del informe."""
    return {"caso": etiqueta, **{k: (bool(v[j]) if k == "exito" else round(float(v[j]), 5)) for k, v in m.items()}}


def figura(nombre, fig):
    FIGURAS.mkdir(parents=True, exist_ok=True)
    fig.tight_layout()
    fig.savefig(FIGURAS / nombre, dpi=200)
    plt.close(fig)


def graficar_respuestas(nombre, t, casos):
    """Cuatro paneles (theta, velocidad de rueda, corriente, voltaje) para uno o mas casos {etiqueta: (x, u)}."""
    fig, ejes = plt.subplots(4, 1, figsize=(7, 7.5), sharex=True)
    for etiqueta, (x, u) in casos.items():
        for eje, senal in zip(ejes, (x[:, 0] / DEG, x[:, 2] / RPM, x[:, 3], u)):
            eje.plot(t, senal, lw=1.2, label=etiqueta)
    for eje, nombre_eje in zip(ejes, (r"$\theta$ [°]", r"$\omega_w$ [rpm]", r"$i$ [A]", r"$u$ [V]")):
        eje.set_ylabel(nombre_eje)
        eje.grid(alpha=0.3)
    ejes[0].legend(loc="upper right", fontsize=8)
    ejes[-1].set_xlabel("Tiempo [s]")
    figura(nombre, fig)


def patada(t0=1.5, duracion=0.02, torque=0.5):
    """Pulso de torque sobre el cubo que simula un golpe lateral (impulso de 0,01 N m s)."""
    return lambda t: torque if t0 <= t < t0 + duracion else 0.0


def entrega1():
    """Avance 1: modelo lineal ideal, estabilidad en lazo abierto, PID por asignacion de polos."""
    p = Parametros().sin_friccion_seca()
    A, B = linealizar(p)
    polos_la = np.linalg.eigvals(A)
    pid = PID.por_asignacion_de_polos(p, wn=20.0, zeta=0.7, p3=5.0)
    Acl = pid.matriz_lazo_cerrado(A, B)
    polos_lc, caracteristico = np.linalg.eigvals(Acl), np.poly(Acl)

    t_la = np.arange(0, 0.6, 1e-3)
    x0 = np.array([1 * DEG, 0, 0, 0])
    X_nl = lazo_abierto(p, x0, t_la)
    X_li = np.array([linalg.expm(A * tk) @ x0 for tk in t_la])
    fig, eje = plt.subplots(figsize=(6, 3.2))
    eje.plot(t_la, X_nl[:, 0] / DEG, label="No lineal")
    eje.plot(t_la, X_li[:, 0] / DEG, "--", label="Lineal")
    eje.axhline(45, color="gray", ls=":", label="Apoyo sobre la cara (45°)")
    eje.set(xlabel="Tiempo [s]", ylabel=r"$\theta$ [°]", ylim=(0, 60))
    eje.legend(fontsize=8); eje.grid(alpha=0.3)
    figura("fig_a1_lazo_abierto.png", fig)

    fig, eje = plt.subplots(figsize=(6, 3.4))
    eje.plot(polos_la.real, polos_la.imag, "x", ms=9, mew=2, label="Lazo abierto")
    eje.plot(polos_lc.real, polos_lc.imag, "o", mfc="none", ms=8, label="Lazo cerrado con PID")
    eje.axvline(0, color="k", lw=0.8)
    eje.set(xlim=(-60, 15), xlabel=r"Re($s$) [1/s]", ylabel=r"Im($s$) [rad/s]")
    eje.legend(fontsize=8, title=f"Polo eléctrico fuera de escala: {polos_la.real.min():.0f} 1/s",
               title_fontsize=7); eje.grid(alpha=0.3)
    figura("fig_a1_polos.png", fig)

    graficar_frecuencia(p, pid, A, B)
    t, X, U = simular(p, pid, [5 * DEG, 0, 0, 0], 3.0, tau_d=patada())
    graficar_respuestas("fig_a1_pid.png", t, {"PID": (X[:, 0], U[:, 0])})
    m = metricas(t[t < 1.5], X[t < 1.5], U[t < 1.5])
    guardar_csv("metricas_a1.csv", [fila("PID, theta0 = 5 grados", m)])
    guardar_csv("estabilidad_a1.csv", [{"tipo": tipo, "polo": f"{z.real:.3f}{z.imag:+.3f}j"}
                                       for tipo, zs in (("lazo_abierto", polos_la), ("lazo_cerrado_pid", polos_lc)) for z in zs])
    return {"A": A, "B": B, "polos_la": polos_la, "pid": pid, "polos_lc": polos_lc,
            "routh": routh(caracteristico), "metricas": m}


def lazo_abierto(p, x0, t):
    """Respuesta sin control (u = 0) del modelo no lineal, con el mismo integrador RK4."""
    X, h = [np.asarray(x0, float)], t[1] - t[0]
    for _ in t[1:]:
        x = X[-1]
        k1 = derivadas(x, 0, p); k2 = derivadas(x + h / 2 * k1, 0, p)
        k3 = derivadas(x + h / 2 * k2, 0, p); k4 = derivadas(x + h * k3, 0, p)
        X.append(x + h / 6 * (k1 + 2 * k2 + 2 * k3 + k4))
    return np.array(X)


def graficar_frecuencia(p, pid, A, B):
    """Bode y Nyquist del lazo L(s) = -C(s) G(s), con G = theta/u y C el PID expresado en voltaje."""
    w = np.logspace(-1, 4, 2000)
    G_jw = np.array([(np.linalg.solve(1j * wk * np.eye(4) - A, B))[0, 0] for wk in w])
    C_jw = p.R / p.K_t * (pid.Kp + pid.Ki / (1j * w) + pid.Kd * 1j * w)
    L_jw = -C_jw * G_jw
    fig = plt.figure(figsize=(8, 3.6))
    ax_m, ax_f, ax_n = fig.add_subplot(2, 2, 1), fig.add_subplot(2, 2, 3), fig.add_subplot(1, 2, 2)
    ax_m.semilogx(w, 20 * np.log10(np.abs(L_jw))); ax_m.set_ylabel("|L| [dB]")
    ax_f.semilogx(w, np.degrees(np.unwrap(np.angle(L_jw)))); ax_f.set(ylabel="Fase [°]", xlabel=r"$\omega$ [rad/s]")
    for signo in (1, -1):
        ax_n.plot(L_jw.real, signo * L_jw.imag, color="C0", lw=1)
    ax_n.plot(-1, 0, "r+", ms=10, mew=2)
    ax_n.set(xlim=(-4, 1), ylim=(-2.5, 2.5), xlabel="Re", ylabel="Im")
    for eje in (ax_m, ax_f, ax_n):
        eje.grid(alpha=0.3)
    figura("fig_a1_frecuencia.png", fig)


def entrega2(n_monte_carlo=200):
    """Avance 2: modelo con friccion completa, PID frente a LQR, sesgo de sensor y Monte Carlo."""
    p = Parametros()
    pid = PID.por_asignacion_de_polos(p.sin_friccion_seca(), wn=20.0, zeta=0.7, p3=5.0)
    lqr = LQR(p.sin_friccion_seca(), maximos_estado=[1 * DEG, 0.5, 300.0, 10.0])
    controladores = {"PID": pid, "LQR": lqr}

    x0 = [5 * DEG, 0, 0, 0]
    respuestas = {n: simular(p, c, x0, 3.0, tau_d=patada(), ruido_std=0.05 * DEG) for n, c in controladores.items()}
    t = respuestas["PID"][0]
    graficar_respuestas("fig_a2_comparacion.png", t, {n: (X[:, 0], U[:, 0]) for n, (_, X, U) in respuestas.items()})
    tabla = [fila(n, metricas(t[t < 1.5], X[t < 1.5], U[t < 1.5])) for n, (_, X, U) in respuestas.items()]

    sesgos = {n: simular(p, c, [0, 0, 0, 0], 20.0, sesgo=1 * DEG) for n, c in controladores.items()}
    t_s = sesgos["PID"][0]
    graficar_respuestas("fig_a2_sesgo.png", t_s, {n: (X[:, 0], U[:, 0]) for n, (_, X, U) in sesgos.items()})
    tabla += [fila(f"{n}, sesgo de 1 grado", metricas(t_s, X, U)) for n, (_, X, U) in sesgos.items()]
    guardar_csv("metricas_a2.csv", tabla)

    rng = np.random.default_rng(1)
    dispersion = lambda v, rel: v * (1 + rel * rng.uniform(-1, 1, n_monte_carlo))
    p_mc = replace(p, m_cubo=dispersion(p.m_cubo, 0.1), I_cubo=dispersion(p.I_cubo, 0.1),
                   I_rueda=dispersion(p.I_rueda, 0.1), K_t=dispersion(p.K_t, 0.05), R=dispersion(p.R, 0.1),
                   tau_c=dispersion(p.tau_c, 0.5))
    x0_mc = np.zeros((n_monte_carlo, 4))
    x0_mc[:, 0] = rng.uniform(-8, 8, n_monte_carlo) * DEG
    sesgo_mc = rng.normal(0, 0.5, n_monte_carlo) * DEG
    resumen, itae = [], {}
    for n, c in controladores.items():
        t_mc, X, U = simular(p_mc, c, x0_mc, 5.0, sesgo=sesgo_mc, ruido_std=0.05 * DEG, semilla=2)
        m = metricas(t_mc, X, U)
        itae[n] = m["ITAE"][m["exito"]]
        resumen.append({"controlador": n, "tasa_exito_pct": round(100 * float(m["exito"].mean()), 1),
                        **{f"{k}_mediana": round(float(np.median(v[m['exito']])), 5)
                           for k, v in m.items() if k != "exito"}})
    guardar_csv("montecarlo_a2.csv", resumen)
    fig, eje = plt.subplots(figsize=(6, 3.2))
    eje.hist([itae["PID"], itae["LQR"]], bins=25, label=["PID", "LQR"])
    eje.set(xlabel="ITAE [rad s²]", ylabel="Corridas"); eje.legend(); eje.grid(alpha=0.3)
    figura("fig_a2_montecarlo.png", fig)
    return {"tabla": tabla, "montecarlo": resumen, "K_lqr": lqr.K}


def exportar_validacion():
    """Trayectorias sin ruido y valores lineales que matlab/Cubo.m (validar) repite en MATLAB y Simulink."""
    p = Parametros()
    p1 = p.sin_friccion_seca()
    pid, lqr = PID.por_asignacion_de_polos(p1, 20.0, 0.7, 5.0), LQR(p1, [1 * DEG, 0.5, 300.0, 10.0])
    x5, x0, nada = [5 * DEG, 0, 0, 0], [0, 0, 0, 0], lambda t: 0.0
    casos = {"a1_pid": (p1, pid, x5, 3.0, patada(), 0.0), "a2_pid": (p, pid, x5, 3.0, patada(), 0.0),
             "a2_lqr": (p, lqr, x5, 3.0, patada(), 0.0), "sesgo_pid": (p, pid, x0, 20.0, nada, DEG),
             "sesgo_lqr": (p, lqr, x0, 20.0, nada, DEG)}
    RESULTADOS.mkdir(exist_ok=True)
    with open(RESULTADOS / "validacion_python.csv", "w", newline="") as f:
        f.write("caso,t,theta,theta_dot,w,i,u\n")
        for nombre, (pp, c, x, tf, td, sesgo) in casos.items():
            t, X, U = simular(pp, c, x, tf, tau_d=td, sesgo=sesgo)
            f.writelines(f"{nombre}," + ",".join(f"{v:.17g}" for v in (tk, *X[k, 0], U[k, 0])) + "\n"
                         for k, tk in enumerate(t))
    A, _ = linealizar(p1)
    valores = {**{f"A{f + 1}{c + 1}": A[f, c] for f in range(4) for c in range(4)},
               **{f"K{c + 1}": lqr.K[0, c] for c in range(4)}, "Kp": pid.Kp, "Ki": pid.Ki, "Kd": pid.Kd}
    guardar_csv("lineal_python.csv", [{"magnitud": k, "valor": f"{v:.17g}"} for k, v in valores.items()])


if __name__ == "__main__":
    exportar_validacion()
    r1 = entrega1()
    print("Polos lazo abierto:", np.round(r1["polos_la"], 3))
    print("PID Kp, Ki, Kd [N m/rad, N m/(rad s), N m s/rad]:", round(r1["pid"].Kp, 4), round(r1["pid"].Ki, 4), round(r1["pid"].Kd, 4))
    print("Polos lazo cerrado:", np.round(r1["polos_lc"], 3))
    print("Primera columna de Routh:", np.round(r1["routh"], 4))
    print("Metricas A1:", fila("PID", r1["metricas"]))
    r2 = entrega2()
    print("K LQR:", np.round(r2["K_lqr"], 4))
    for f in r2["tabla"] + r2["montecarlo"]:
        print(f)

"""Figuras de la simulacion de referencia para interpretar el contraste con MATLAB."""

from pathlib import Path

import matplotlib
import numpy as np

matplotlib.use("Agg")
import matplotlib.pyplot as plt

from modelo import DEG, RPM

FIGURAS = Path(__file__).resolve().parents[1] / "resultados" / "figuras"


def figura(nombre, fig):
    """Conserva la resolucion de las figuras incluidas en el informe."""
    FIGURAS.mkdir(parents=True, exist_ok=True)
    fig.tight_layout()
    fig.savefig(FIGURAS / nombre, dpi=200)
    plt.close(fig)


def graficar_respuestas(nombre, respuestas):
    """Compara la primera corrida de cada controlador en unidades del informe."""
    fig, ejes = plt.subplots(4, 1, figsize=(7, 7.5), sharex=True)
    for etiqueta, (t, X, U) in respuestas.items():
        x, u = X[:, 0], U[:, 0]
        for eje, senal in zip(ejes, (x[:, 0] / DEG, x[:, 2] / RPM, x[:, 3], u)):
            eje.plot(t, senal, lw=1.2, label=etiqueta)
    for eje, nombre_eje in zip(ejes, (r"$\theta$ [°]", r"$\omega_w$ [rpm]", r"$i$ [A]", r"$u$ [V]")):
        eje.set_ylabel(nombre_eje)
        eje.grid(alpha=0.3)
    ejes[0].legend(loc="upper right", fontsize=8)
    ejes[-1].set_xlabel("Tiempo [s]")
    figura(nombre, fig)


def graficar_caida(t_la, X_nl, X_li):
    """Muestra cuando la aproximacion lineal deja de describir la caida."""
    fig, eje = plt.subplots(figsize=(6, 3.2))
    eje.plot(t_la, X_nl[:, 0] / DEG, label="No lineal")
    eje.plot(t_la, X_li[:, 0] / DEG, "--", label="Lineal")
    eje.axhline(45, color="gray", ls=":", label="Apoyo sobre la cara (45°)")
    eje.set(xlabel="Tiempo [s]", ylabel=r"$\theta$ [°]", ylim=(0, 60))
    eje.legend(fontsize=8)
    eje.grid(alpha=0.3)
    figura("fig_a1_lazo_abierto.png", fig)


def graficar_polos(polos_la, polos_lc):
    """Contrasta los polos mecanicos con y sin realimentacion."""
    fig, eje = plt.subplots(figsize=(6, 3.4))
    eje.plot(polos_la.real, polos_la.imag, "x", ms=9, mew=2, label="Lazo abierto")
    eje.plot(polos_lc.real, polos_lc.imag, "o", mfc="none", ms=8, label="Lazo cerrado con PID")
    eje.axvline(0, color="k", lw=0.8)
    eje.set(xlim=(-60, 15), xlabel=r"Re($s$) [1/s]", ylabel=r"Im($s$) [rad/s]")
    eje.legend(fontsize=8, title=f"Polo eléctrico fuera de escala: {polos_la.real.min():.0f} 1/s",
               title_fontsize=7)
    eje.grid(alpha=0.3)
    figura("fig_a1_polos.png", fig)


def graficar_frecuencia(pid, A, B):
    """Bode y Nyquist del lazo L(s) = -C(s) G(s), con G = theta/u y C el PID expresado en voltaje."""
    w = np.logspace(-1, 4, 2000)
    G_jw = np.array([(np.linalg.solve(1j * wk * np.eye(4) - A, B))[0, 0] for wk in w])
    C_jw = pid.p.R / pid.p.K_t * (pid.Kp + pid.Ki / (1j * w) + pid.Kd * 1j * w)
    L_jw = -C_jw * G_jw
    fig = plt.figure(figsize=(8, 3.6))
    ax_m, ax_f, ax_n = fig.add_subplot(2, 2, 1), fig.add_subplot(2, 2, 3), fig.add_subplot(1, 2, 2)
    ax_m.semilogx(w, 20 * np.log10(np.abs(L_jw)))
    ax_m.set_ylabel("|L| [dB]")
    ax_f.semilogx(w, np.degrees(np.unwrap(np.angle(L_jw))))
    ax_f.set(ylabel="Fase [°]", xlabel=r"$\omega$ [rad/s]")
    for signo in (1, -1):
        ax_n.plot(L_jw.real, signo * L_jw.imag, color="C0", lw=1)
    ax_n.plot(-1, 0, "r+", ms=10, mew=2)
    ax_n.set(xlim=(-4, 1), ylim=(-2.5, 2.5), xlabel="Re", ylabel="Im")
    for eje in (ax_m, ax_f, ax_n):
        eje.grid(alpha=0.3)
    figura("fig_a1_frecuencia.png", fig)


def graficar_montecarlo(itae):
    """Compara la distribucion del error solo en las corridas exitosas."""
    fig, eje = plt.subplots(figsize=(6, 3.2))
    eje.hist(list(itae.values()), bins=25, label=list(itae))
    eje.set(xlabel="ITAE [rad s²]", ylabel="Corridas")
    eje.legend()
    eje.grid(alpha=0.3)
    figura("fig_a2_montecarlo.png", fig)

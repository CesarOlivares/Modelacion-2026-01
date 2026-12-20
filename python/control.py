"""Control de referencia para comparar ganancias y trayectorias con MATLAB."""

import numpy as np
from scipy import linalg

from modelo import DEG, TS, discretizar, linealizar

# Par dominante (frecuencia natural en rad/s y amortiguamiento) y rapidez del polo real del A1.
POLOS_PID = (20.0, 0.7, 5.0)
# Escalas de Bryson para penalizar theta, theta_dot, w e i. No son limites del motor.
MAXIMOS_ESTADO = (DEG, 0.5, 300.0, 10.0)


class PID:
    """Regula la inclinacion con derivada medida por el giroscopio."""

    def __init__(self, p, polos=POLOS_PID):
        """Iguala el polinomio reducido a I (s + p3)(s^2 + 2 zeta wn s + wn^2)."""
        wn, zeta, p3 = polos
        self.p = p
        self.Kp = p.M_grav + p.I_barra * (wn ** 2 + 2 * zeta * wn * p3)
        self.Ki = p.I_barra * p3 * wn ** 2
        self.Kd = p.I_barra * (p3 + 2 * zeta * wn)

    def reiniciar(self, n):
        """Aisla la integral de cada corrida al reutilizar el controlador."""
        self.integral = np.zeros(n)

    def voltaje(self, y, planta):
        """Evita acumular error al saturar por corriente o voltaje."""
        theta, theta_dot = y[:, 0], y[:, 1]
        candidato = self.integral + theta * TS
        u = self._a_voltaje(self.Kp * theta + self.Ki * candidato + self.Kd * theta_dot)
        libre = (np.abs(u) < planta.V_max) & (np.abs(u - planta.K_t * y[:, 2]) < planta.R * planta.I_max_A)
        self.integral = np.where(libre, candidato, self.integral)
        return u

    def _a_voltaje(self, tau):
        """Aproxima el motor como fuente de torque para el diseno del PID."""
        return self.p.R / self.p.K_t * tau

    def matriz_lazo_cerrado(self, A, B):
        """Matriz del lazo cerrado lineal con el integrador como quinto estado."""
        k = self._a_voltaje(np.array([self.Kp, self.Kd, 0, 0]))
        return np.block([[A + B @ k[None], B * self._a_voltaje(self.Ki)], [np.eye(1, 4), np.zeros((1, 1))]])


class LQR:
    """Realimentacion de los cuatro estados u = -K x, con K del LQR discreto y pesos por regla de Bryson."""

    def __init__(self, p, maximos_estado=MAXIMOS_ESTADO):
        """Resuelve Riccati para el muestreo digital con retenedor de orden cero."""
        A, B = linealizar(p)
        Ad, Bd = discretizar(A, B)
        Q, R = np.diag(1 / np.asarray(maximos_estado) ** 2), np.array([[1 / p.V_max ** 2]])
        P = linalg.solve_discrete_are(Ad, Bd, Q, R)
        self.K = np.linalg.solve(R + Bd.T @ P @ Bd, Bd.T @ P @ Ad)
        self.Ad, self.Bd = Ad, Bd

    def reiniciar(self, n):
        """El LQR sin integrador no conserva memoria entre corridas."""

    def voltaje(self, y, planta):
        """Realimenta los estados medidos para incluir el giro de la rueda."""
        return -y @ self.K[0]

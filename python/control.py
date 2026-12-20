"""Control de referencia para comparar ganancias y trayectorias con MATLAB."""

from dataclasses import replace

import numpy as np
from scipy import linalg

from modelo import DEG, I_PICO_A, TS, discretizar, linealizar

# Par dominante (frecuencia natural en rad/s y amortiguamiento) y rapidez del polo real del A1.
POLOS_PID = (20.0, 0.7, 5.0)
# Escalas de Bryson para penalizar theta, theta_dot, w e i. No son limites del motor.
MAXIMOS_ESTADO = (DEG, 0.5, 300.0, I_PICO_A)
W_DISENO = 1.0  # Pendiente efectiva a baja velocidad, solo para la sintesis.
MAXIMO_INTEGRAL_RAD = 30.0  # Un segundo de giro residual a 30 rad/s.


class PID:
    """Regula la inclinacion con derivada medida por el giroscopio."""

    Kw = 0.0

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
        theta, theta_dot = y[:, 0] + self.Kw * y[:, 2], y[:, 1]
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
        k = self._a_voltaje(np.array([self.Kp, self.Kd, self.Kp * self.Kw, 0]))
        return np.block([[A + B @ k[None], B * self._a_voltaje(self.Ki)],
                         [np.array([[1, 0, self.Kw, 0]]), np.zeros((1, 1))]])


class PIDRueda(PID):
    """Corrige la referencia de inclinacion para descargar el giro mediante la gravedad."""

    Kw = 1.5e-4  # Lazo externo de aproximadamente 1 rad/s, mas lento que el angular.


class LQR:
    """Realimentacion de los cuatro estados u = -K x, con K del LQR discreto y pesos por regla de Bryson."""

    def __init__(self, p, maximos_estado=MAXIMOS_ESTADO):
        """Resuelve Riccati para el muestreo digital con retenedor de orden cero."""
        Ad, Bd = self.modelo(p)
        Q, R = np.diag(1 / np.asarray(maximos_estado) ** 2), np.array([[1 / p.V_max ** 2]])
        P = linalg.solve_discrete_are(Ad, Bd, Q, R)
        self.K = np.linalg.solve(R + Bd.T @ P @ Bd, Bd.T @ P @ Ad)
        self.Ad, self.Bd = Ad, Bd

    def modelo(self, p):
        """La pendiente local extrema del reposo sobreestima la friccion durante la recuperacion."""
        return discretizar(*linealizar(replace(p, w_suave=W_DISENO)))

    def reiniciar(self, n):
        """El LQR sin integrador no conserva memoria entre corridas."""

    def voltaje(self, y, planta):
        """Realimenta los estados medidos para incluir el giro de la rueda."""
        return -y @ self.K[0]


class LQI(LQR):
    """Integra giro porque integrar theta con sesgo impondria una inclinacion real sin equilibrio."""

    def __init__(self, p):
        """Incluye el desplazamiento de rueda en los pesos de Bryson."""
        super().__init__(p, (*MAXIMOS_ESTADO, MAXIMO_INTEGRAL_RAD))

    def modelo(self, p):
        """Agrega la integral de la velocidad con la misma actualizacion causal que Simulink."""
        A, B = super().modelo(p)
        return np.vstack((np.column_stack((A, np.zeros(4))), [0, 0, TS, 0, 1])), np.vstack((B, [0]))

    def reiniciar(self, n):
        """Cada corrida parte sin giro acumulado."""
        self.integral = np.zeros(n)

    def voltaje(self, y, planta):
        """Retiene la integral anterior para calcular la orden de la muestra actual."""
        u = -y @ self.K[0, :4] - self.K[0, 4] * self.integral
        self.integral += TS * y[:, 2]
        return u

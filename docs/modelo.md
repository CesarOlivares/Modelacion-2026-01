# Cubo de reacción de un eje

## Modelo

El cubo se apoya sobre una arista y la rueda gira en un eje paralelo a ella. El estado reúne la inclinación $\theta$ respecto de la vertical, la velocidad angular $\dot\theta$, la velocidad de la rueda respecto del cubo $\omega_w$ y la corriente $i$. El motor recibe el voltaje $u$ y el cubo puede recibir un torque externo $\tau_d$.

Las ecuaciones de Euler-Lagrange y el balance eléctrico usan los [parámetros de Bobrow y del motor maxon](fuentes.md#3-parámetros-del-modelo).

$$\bar I\,\ddot\theta = m g d \sin\theta - K_t i + \tau_f(\omega_w) + \tau_d$$

$$I_w(\ddot\theta + \dot\omega_w) = K_t i - \tau_f(\omega_w)$$

$$L\,\dot i = u - R i - K_e \omega_w$$

$$\tau_f(\omega_w) = \tau_c \tanh(\omega_w/\omega_s) + b_w \omega_w + c_d\,\omega_w|\omega_w|$$

Aquí $K_e=K_t$ en unidades SI. El Avance 1 conserva solo la fricción viscosa y limita $|u|$ a 24 V. El modelo completo incluye el arrastre y regulariza la fricción de Coulomb con $\omega_s=0{,}1$ rad/s para evitar saltos al invertir el giro. Al alcanzar 45° el cubo apoya una cara y deja de valer el modelo sobre la arista.

## Argumento de control

El PID usa la inclinación y su derivada. La asignación de polos parte del modelo reducido $\bar I\ddot\theta=m g d\,\theta-\tau$ con frecuencia natural de 20 rad/s, amortiguamiento de 0,7 y un tercer polo en $-5$ s$^{-1}$. La estabilidad se comprueba en el modelo completo.

El cero de la planta en el origen cancela el integrador del PID en la transferencia del lazo. El modelo de estados conserva un modo libre asociado a la velocidad de la rueda. Por eso el cubo puede volver a la vertical mientras la rueda sigue girando. Un sesgo persistente de la IMU puede llevar la rueda a una velocidad que deje poco voltaje disponible para corregir la inclinación.

El LQR discreto realimenta los cuatro estados y pondera sus desviaciones con la regla de Bryson. Para aislar el efecto de medir el giro de la rueda, ambos reguladores se ensayan con las mismas condiciones iniciales, perturbaciones y realizaciones de ruido. El [ensayo con sesgo](../resultados/metricas_a2.csv) permite comparar la inclinación, la velocidad máxima y el esfuerzo de control.

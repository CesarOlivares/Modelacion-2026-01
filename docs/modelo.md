# Cubo de reacción de un eje

## Modelo

El cubo se apoya sobre una arista y la rueda gira en un eje paralelo a ella. El estado reúne la inclinación $\theta$ respecto de la vertical, la velocidad angular $\dot\theta$, la velocidad de la rueda respecto del cubo $\omega_w$ y la corriente $i$. El motor recibe el voltaje $u$ y el cubo puede recibir un torque externo $\tau_d$.

Las ecuaciones de Euler-Lagrange y el balance eléctrico usan los [parámetros de Bobrow y del motor maxon](fuentes.md#3-parámetros-del-modelo).

$$\bar I\,\ddot\theta = m g d \sin\theta - K_t i + \tau_f(\omega_w) + \tau_d$$

$$I_w(\ddot\theta + \dot\omega_w) = K_t i - \tau_f(\omega_w)$$

$$L\,\dot i = u - R i - K_e \omega_w$$

$$\tau_f(\omega_w) = \tau_c \tanh(\omega_w/\omega_s) + b_w \omega_w + c_d\,\omega_w|\omega_w|$$

Aquí $K_e=K_t$ en unidades SI. El Avance 1 conserva solo la fricción viscosa y limita $|u|$ a 24 V. El modelo completo incluye el arrastre y regulariza la fricción de Coulomb con $\omega_s=0{,}1$ rad/s para evitar saltos al invertir el giro. Al alcanzar 45° el cubo apoya una cara y deja de valer el modelo sobre la arista.

## Actuador del Avance 2

El controlador entrega una orden $u_c$ cada 2 ms. El puente limita la tensión en función de la fuerza contraelectromotriz instantánea $e=K_e\omega_w$. Si $S_a(v)=\max(-a,\min(v,a))$, la tensión aplicada al motor es

$u=S_{0{,}98V_{CC}}\left(e+S_{R I_{\max}}(u_c-e)\right).$

Con $V_{CC}=24$ V e $I_{\max}=15$ A, el límite de salida es 23,52 V en ambos sentidos. Los detalles del fabricante y el balance de torques se encuentran en [fuentes](fuentes.md#límites-del-actuador-para-el-avance-2).

La ecuación eléctrica conserva la inductancia. Dentro del intervalo de velocidades en que el puente puede imponer el límite, al llegar a $i=I_{\max}$ se cumple $\dot i\leq0$ y en $i=-I_{\max}$ se cumple $\dot i\geq0$. El modelo evalúa el límite en cada etapa de integración y registra la tensión efectiva al comienzo de cada período de control. Si una fuerza externa llevara la rueda a $|e|>0{,}98V_{CC}+R I_{\max}$, el voltaje disponible sería insuficiente para garantizar el límite de corriente.

El PID suspende la integración cuando la orden alcanza el límite de salida o el de corriente. Para ello se supone que dispone de la indicación de saturación del puente, calculada a partir del giro de la rueda y la orden de voltaje.

## Argumento de control

El PID usa la inclinación y su derivada. La asignación de polos parte del modelo reducido $\bar I\ddot\theta=m g d\,\theta-\tau$ con frecuencia natural de 20 rad/s, amortiguamiento de 0,7 y un tercer polo en $-5$ s$^{-1}$. La estabilidad se comprueba en el modelo completo.

El cero de la planta en el origen cancela el integrador del PID en la transferencia del lazo. El modelo de estados conserva un modo libre asociado a la velocidad de la rueda. Por eso el cubo puede volver a la vertical mientras la rueda sigue girando. Un sesgo persistente de la IMU puede llevar la rueda a una velocidad que deje poco voltaje disponible para corregir la inclinación.

El LQR discreto realimenta los cuatro estados y pondera sus desviaciones con la regla de Bryson. Para aislar el efecto de medir el giro de la rueda, ambos reguladores se ensayan con las mismas condiciones iniciales, perturbaciones y realizaciones de ruido. El [ensayo con sesgo](../resultados/metricas_a2.csv) permite comparar la inclinación, la velocidad máxima y el esfuerzo de control.

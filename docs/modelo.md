# Cubo de reacción de un eje

## Modelo

El cubo se apoya sobre una arista y la rueda gira en un eje paralelo a ella. El estado reúne la inclinación $\theta$ respecto de la vertical, la velocidad angular $\dot\theta$, la velocidad de la rueda respecto del cubo $\omega_w$ y la corriente $i$. El motor recibe el voltaje $u$ y el cubo puede recibir un torque externo $\tau_d$.

Las ecuaciones de Euler-Lagrange y el balance eléctrico usan los [parámetros de Bobrow y del motor maxon](fuentes.md#3-parámetros-del-modelo).

$$\bar I\,\ddot\theta = m g d \sin\theta - K_t i + \tau_f(\omega_w) + \tau_d$$

$$I_w(\ddot\theta + \dot\omega_w) = K_t i - \tau_f(\omega_w)$$

$$L\,\dot i = u - R i - K_e \omega_w$$

$$\tau_f(\omega_w) = \tau_c \tanh(\omega_w/\omega_s) + b_w \omega_w + c_d\,\omega_w|\omega_w|$$

Aquí $K_e=K_t$ en unidades SI. El Avance 1 conserva solo la fricción viscosa y limita $|u|$ a 24 V. El modelo completo incluye el arrastre y regulariza la fricción de Coulomb con $\omega_s=0{,}1$ rad/s para evitar saltos al invertir el giro. Al alcanzar 45° el cubo apoya una cara y deja de valer el modelo sobre la arista.

## Desplazamiento del centro de masa

El protocolo de robustez agrega un desplazamiento transversal $\delta$ medido desde la diagonal nominal, con la convención de signo de la ecuación de gravedad. La contribución gravitatoria pasa a $mg(d\sin\theta+\delta\cos\theta)$ y la inercia respecto de la arista usa la distancia cuadrática $d^2+\delta^2$. El equilibrio cercano a la vertical queda en $\theta_e=-\arctan(\delta/d)$. El criterio de recuperación usa esta referencia física, y también se registra por separado la permanencia alrededor de $\theta=0$. [Ensayos de sensibilidad](../resultados/avance2/sensibilidad.csv)

## Actuador del Avance 2

El controlador entrega una orden $u_c$ cada 2 ms. El puente limita la tensión en función de la fuerza contraelectromotriz instantánea $e=K_e\omega_w$. Si $S_a(v)=\max(-a,\min(v,a))$, la tensión aplicada al motor es

$u=S_{0{,}98V_{CC}}\left(e+S_{R I_{\max}}(u_c-e)\right).$

Con $V_{CC}=24$ V e $I_{\max}=15$ A, el límite de salida es 23,52 V en ambos sentidos. Los detalles del fabricante y el balance de torques se encuentran en [fuentes](fuentes.md#límites-del-actuador-para-el-avance-2).

La ecuación eléctrica conserva la inductancia. Dentro del intervalo de velocidades en que el puente puede imponer el límite, al llegar a $i=I_{\max}$ se cumple $\dot i\leq0$ y en $i=-I_{\max}$ se cumple $\dot i\geq0$. El modelo evalúa el límite en cada etapa de integración y registra la tensión efectiva al comienzo de cada período de control. Si una fuerza externa llevara la rueda a $|e|>0{,}98V_{CC}+R I_{\max}$, el voltaje disponible sería insuficiente para garantizar el límite de corriente.

**Supuesto del límite de corriente.** Cuando la consigna exigiría más corriente que el pico, el puente reduce la tensión desde el inicio de la subida, incluso si la corriente instantánea aún está por debajo del límite. Un lazo de corriente real podría aplicar la tensión completa hasta acercarse al pico. La aproximación hace más lenta la subida en ese intervalo. La constante eléctrica $L/R$ vale 0,59 ms frente a 2 ms de muestreo. El modelo sirve para comparar la regulación del cubo, con esa limitación en los transitorios eléctricos.

El PID suspende la integración cuando la orden alcanza el límite de salida o el de corriente. Para ello se supone que dispone de la indicación de saturación del puente, calculada a partir del giro de la rueda y la orden de voltaje.

## Argumento de control

El PID usa la inclinación y su derivada. La asignación de polos parte del modelo reducido $\bar I\ddot\theta=m g d\,\theta-\tau$ con frecuencia natural de 20 rad/s, amortiguamiento de 0,7 y un tercer polo en $-5$ s$^{-1}$. La estabilidad se comprueba en el modelo completo.

El cero de la planta en el origen cancela el integrador del PID en la transferencia del lazo. El modelo de estados conserva un modo libre asociado a la velocidad de la rueda. Por eso el cubo puede volver a la vertical mientras la rueda sigue girando. Un sesgo persistente de la IMU puede llevar la rueda a una velocidad que deje poco voltaje disponible para corregir la inclinación.

El LQR discreto realimenta los cuatro estados y pondera sus desviaciones con la regla de Bryson. Para aislar el efecto de medir el giro de la rueda, los cuatro reguladores se ensayan con las mismas condiciones iniciales, perturbaciones y realizaciones de ruido. El [ensayo con sesgo](../resultados/metricas_a2.csv) permite comparar la inclinación, la velocidad máxima y el esfuerzo de control.


El [diseño de control](control.md) distingue el modelo empleado en la síntesis del Jacobiano físico en reposo. La [linealización](linealizacion.md) y la [identificación del motor](identificacion.md) contrastan esas aproximaciones en distintos regímenes.

## Velocidad en vacío

Con el cubo bloqueado, la fuerza contraelectromotriz impone la cota ideal $V/K_e$. A 24 V resulta 716,42 rad/s y con el ESCON a 23,52 V, 702,09 rad/s. Al [integrar el motor con fricción](../resultados/velocidad_vacio.csv) desde reposo durante 2 s se obtienen 6689,59 y 6556,73 rpm, respectivamente. La comparación a la tensión del catálogo da un error de −0,16 % respecto a 6700 rpm. La segunda cifra incluye además la caída de tensión del puente. No se recorta la velocidad en el integrador.

## Mapa de no linealidades y límites

Las ecuaciones están en [modelo.py](../python/modelo.py) y [Cubo.m](../matlab/Cubo.m). La medición y la retención se implementan en [simulacion.py](../python/simulacion.py), [Sensores.m](../matlab/Sensores.m) y la simulación de Cubo. Los bloques corresponden al [generador de Simulink](../matlab/CuboSimulink.m). Los [parámetros y las fuentes](fuentes.md) distinguen las fichas técnicas de los supuestos.

| Efecto | Ley y parámetro | Origen | Bloque | Consecuencia y ensayo |
|---|---|---|---|---|
| Gravedad | $mgd\sin\theta$ | Geometría de Bobrow | Planta/Mecanica | Cambia el torque al alejarse de la vertical, E1 y barrido angular E6 |
| Coulomb | $\tau_c\tanh(\omega_w/\omega_s)$ | Bobrow y regularización supuesta | Planta/Friccion | Aumenta la pendiente cerca del reposo, E1 y E3 |
| Arrastre | $c_d\omega_w\,\mathrm{abs}(\omega_w)$ | Bobrow | Planta/Friccion | Reduce la velocidad en vacío, E3 |
| Corriente | $e+S_{RI_{max}}(u_c-e)$ | ESCON y motor maxon | Driver | Acota el torque y el frenado, E1 y E2 |
| Tensión | $S_{0,98 V_{CC}}(u)$ | ESCON | Saturacion | La fem reduce la reserva de torque a alta velocidad, E3 |
| Integración condicional | Conservar integral si se alcanza algún límite | Diseño PID | Controlador/PID y PIDrueda | Evita acumular error de saturación, E1 y E2 |
| Cuantización | $q\,\mathrm{round}(x/q)$ | Encoder y ADC supuestos | Sensores | Introduce escalones en giro y corriente, E1 y E3 |
| Apoyo de una cara | Fin al superar ±45° | Geometría | Planta/Detener | Evita extrapolar la caída con sesgo, E3 |

El retardo es lineal. El bloque Retardo selecciona $u_c[k-d]$ con memoria inicial nula y $d=0,1,2$ en la referencia y las dos variantes de E8.

## Supuestos mecánicos

| Efecto omitido | Estimación de orden de magnitud |
|---|---|
| Fricción del pivote | Con un desplazamiento supuesto de 0,1 mm de la reacción de apoyo, el momento resistente sería del orden de $0,85\times9,81\times10^{-4}=8,34\times10^{-4}$ N·m. Equivale a unos 0,054° de inclinación bajo gravedad cerca del equilibrio. El valor depende del contacto y no se incorpora como torque medido. |


## Sensibilidad de Coulomb

El [barrido de E1 y E3](../resultados/sensibilidad_coulomb.csv) mantiene fijas las ganancias y las muestras de sensor. Al cambiar el ancho de 0,1 a 0,01 o 1 rad/s, la mayor variación absoluta del ITAE fue de 3,78 % en E3 con LQI. La diferencia máxima de velocidad final fue de 4,16 rpm en E1 con PID de rueda. Respecto a −9,45 rpm, eso supera el 5 %. Se conservan 0,1 rad/s porque la transición queda por debajo de un paso del encoder (0,3835 rad/s) y evita introducir la pendiente diez veces mayor del ancho mínimo. La pendiente en reposo sigue siendo una fuente de incertidumbre importante para la estabilidad local.

En una caída, Python y MATLAB retienen la última muestra para señalar el fracaso y Simulink detiene la integración. En ese caso el ITAE con la cola retenida sirve para penalizar la caída y la velocidad final corresponde al instante de caída. Ninguna de las dos cifras describe el movimiento posterior al contacto.

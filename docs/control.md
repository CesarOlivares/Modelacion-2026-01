# Diseño de los controladores digitales

## Comparación reproducible

Desde la carpeta de MATLAB, ejecutar las dos instrucciones siguientes. La primera calcula las ganancias y los márgenes en los puntos de operación. La segunda vuelve a ejecutar la búsqueda del PID en el modelo no lineal.

~~~matlab
Diseno.generar()
DisenoPID.generar()
~~~

La [tabla de ganancias](../resultados/control_ganancias.csv) indica el orden de los coeficientes y la corriente máxima de cada controlador en E1 y E2. Ambos casos parten de cinco grados de inclinación. E2 añade un golpe de 0,5 N m entre 1,50 y 1,52 s. Se usan sensores ideales, sin retardo, para aislar el efecto de la sintonía. La [tabla del PID](../resultados/control_optimizacion.csv) separa el ITAE, la tensión RMS y el pico de corriente de cada ensayo.

La columna `pico_postgolpe_A` acota la búsqueda del máximo al tramo de E2 que empieza al aplicar el golpe. El máximo de todo E2 puede coincidir con el de E1 cuando el mayor esfuerzo corresponde a la inclinación inicial.

## PID y descarga de la rueda

La planta libre cae, por lo que no proporciona la curva de reacción estable que requiere el método de Ziegler y Nichols en lazo abierto. La variante de ganancia crítica supone que se empieza con un lazo proporcional estable. Aquí la transferencia de tensión a inclinación tiene un cero en el origen. La acción proporcional deja intacto el término independiente negativo del polinomio característico continuo, de modo que persiste una raíz real positiva. El diseño por polos aproxima el motor como fuente de torque. Los parámetros se obtienen al igualar los coeficientes de los dos polinomios siguientes.

$$\bar I s^3+K_d s^2+(K_p-mgd)s+K_i
=\bar I(s+p_3)(s^2+2\zeta\omega_n s+\omega_n^2).$$

La frecuencia natural de 20 rad/s supera la tasa de caída y se mantiene por debajo del polo eléctrico. El amortiguamiento de 0,7 limita el sobrepaso del par dominante. El polo real de $-5$ s$^{-1}$ introduce una corrección más lenta. El giroscopio aporta la derivada sin diferenciar las medidas de inclinación.

La orden se actualiza cada 2 ms, con 25 muestras por cada $1/\omega_n$. El integrador usa el rectángulo de la muestra actual para evitar un ciclo adicional de demora. Si la orden supera la tensión o la corriente disponible, se descarta ese incremento para evitar que el error acumulado prolongue la saturación.

El polo del PID en $s=0$ del Avance 1 corresponde a un modo en que la rueda sigue girando aun cuando el cubo haya recuperado la vertical. Un sesgo persistente consume la reserva de tensión por fuerza contraelectromotriz. En el Avance 1 el cubo cayó a los 4,47 s con un sesgo de 1°. Ese tiempo corresponde a la planta anterior.

El lazo externo usa $e=\theta+K_w\omega_w$. Si el lazo interno es rápido, $\theta\approx-K_w\omega_w$ y la gravedad descarga la rueda con una tasa aproximada $mgdK_w/I_w$. Con $K_w=1{,}5\cdot10^{-4}$ s, esa tasa es 1,06 rad/s, cerca de una quinta parte de la rapidez del polo real del PID. La aproximación pierde validez al saturar.

## Búsqueda del PID

El método de Nelder y Mead de MATLAB busca incrementos logarítmicos respecto de las ganancias por polos. Así las tres ganancias permanecen positivas. Para cada candidato se simulan E1 y E2 sin reemplazar el puente ni la fricción por aproximaciones lineales. La función de costo emplea medias aritméticas sobre ambos ensayos.

$$J=\overline{\mathrm{ITAE}}+\lambda\overline{V_{\mathrm{RMS}}},\qquad
\lambda=0{,}1\,\frac{\overline{\mathrm{ITAE}}_{\mathrm{polos}}}
{\overline{V_{\mathrm{RMS}}}_{\mathrm{polos}}}.$$

La contribución inicial del voltaje es el 10 % de la del error. Caer o superar el límite de corriente invalida al candidato. La columna de tiempo en el límite mide el porcentaje de muestras cuya corriente absoluta alcanza al menos el 99 % del pico admisible. El estado 1 de la búsqueda indica convergencia y el estado 0 indica que agotó el presupuesto de evaluaciones.

La búsqueda agotó las evaluaciones. El mejor candidato redujo el ITAE en ambos ensayos a costa de aumentar la tensión RMS y multiplicar por más de nueve el tiempo cerca del límite de corriente. Con la asignación por polos, ese tiempo quedó por debajo del 1 % en ambos casos. Se mantiene esta última sintonía como referencia para las pruebas cruzadas. Las ganancias elevadas del candidato requieren una prueba específica con ruido y retardo antes de adoptarlas.

## LQR y LQI

El LQR discreto usa $u=-Kx$ en variables de desviación. La regla de Bryson pondera cada variable con el inverso del cuadrado de su escala. Para la inclinación se adopta 1°, para la velocidad del cubo 0,5 rad/s, para la rueda 300 rad/s y para la corriente el pico del ESCON. El esfuerzo se escala con la tensión máxima disponible. Son pesos relativos del problema de Riccati. Los límites físicos se aplican después del cálculo de la orden.

El LQI incorpora $z_{k+1}=z_k+T_s\omega_{w,k}$ y calcula la orden con $z_k$. La escala de 30 rad equivale a un segundo a 30 rad/s. Este estado penaliza el giro sostenido. Integrar la inclinación medida con sesgo exigiría mantener una inclinación real distinta de la vertical.

## Interpretación de los márgenes

La [tabla de márgenes](../resultados/control_margenes.csv) estudia las perturbaciones alrededor del reposo y de un giro compensado de 1000 rpm. En el segundo punto se restan los valores de equilibrio de rueda, corriente y tensión antes de analizar la ley. Se supone que el integrador de rueda procesa la desviación del giro respecto de su referencia. La comparación indica qué cambia al variar la pendiente de la fricción. Una orden de regulación hacia cero en el simulador no mantiene por sí sola el segundo equilibrio.

El análisis local supone medición continua en amplitud, retención de orden cero y ausencia de saturación. La derivada de la fricción usa la regularización de la planta. Para diseñar LQR y LQI se usa un ancho de 1 rad/s que suaviza la pendiente en reposo. Por ello los polos del modelo de diseño pueden diferir de los de la planta analizada con su ancho nominal de 0,1 rad/s.

La columna `modelo` distingue las filas de la planta nominal de las dos comprobaciones de diseño de Riccati. Con la pendiente nominal, los cuatro lazos tienen algún polo fuera del círculo unitario en reposo. A 1000 rpm, el PID conserva un polo unitario y los otros tres reguladores son localmente asintóticos. Un ensayo que termina con inclinación pequeña puede cumplir su criterio de éxito aunque la convergencia al reposo exacto falle. Por eso se conservan tanto la clasificación local como las pruebas de duración finita.

La apertura se hace en la entrada de tensión y se incluye la memoria digital de cada regulador. Con $u=-Kx_a$, la transferencia de retorno es $L(z)=K(zI-A_a)^{-1}B_a$. Los autovalores de $A_a-B_aK$ clasifican la estabilidad interna. El PID conserva el modo libre en $z=1$ en esa clasificación. El cálculo escalar del lazo cancela ese factor común mediante el cociente de los polinomios característicos del sistema cerrado y abierto.

- El margen de ganancia más próximo se expresa en dB con signo. Las columnas inferior y superior distinguen reducciones y aumentos de ganancia. Un límite infinito indica que no se detectó cruce en esa dirección.
- El margen de fase conserva el signo del cruce más próximo. Para cada cruce de ganancia unitaria se convierte la fase adicional hasta $-180$° en un tiempo equivalente y se toma el menor. Es un retardo de fase puro, sin redondear a períodos enteros.
- $M_s=\|1/(1+L)\|_\infty$ mide el pico de sensibilidad a la entrada del actuador. Para el PID marginal describe la transferencia reducida. En un lazo inestable la tabla conserva los cruces geométricos de Bode y registra retardo admisible cero y $M_s$ infinito.

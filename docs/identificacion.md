# Identificación del conjunto motor y rueda

El banco bloquea la estructura y conserva dos estados, corriente y velocidad relativa de la rueda. La entrada es el voltaje aplicado y la salida usada en el ajuste es la lectura del encoder. Las muestras son simuladas y permiten comprobar si el método recupera la dinámica programada. Una comparación con un motor físico requeriría sustituir los CSV por registros de banco.

## Reproducción

Desde `matlab/`, con Simulink, Control System Toolbox, System Identification Toolbox y Optimization Toolbox, ejecutar

```matlab
Identificacion.ejecutar()
assertSuccess(runtests('test_identificacion'))
```

`IdentificacionBanco.generar()` reconstruye el [modelo de Simulink](../simulink/motor_banco.slx) y los registros. `Identificacion.analizar()` repite los ajustes sobre los archivos existentes. El lector comprueba las columnas `t_s`, `u_V` y `w_rad_s`, los valores finitos, la longitud y la continuidad temporal.

## Experimento

Ambos registros duran 60 s con muestreo de 2 ms. Las diez frecuencias del multiseno van de 0,31 a 91,73 Hz. Las componentes de baja frecuencia tienen mayor amplitud para excitar el polo mecánico. Incluso la más lenta completa varios ciclos en la validación. Una señal binaria independiente se sortea en cada muestra y aporta excitación de banda ancha. Los 250 Hz de Nyquist quedan por debajo de la frecuencia eléctrica aproximada de 272 Hz. Por eso se fija la inductancia de catálogo durante el ajuste físico.

- El [ensayo en giro positivo](../datos/motor_offset.csv) parte del equilibrio a 120 rad/s. El multiseno de 2,8 V pico y la componente binaria de ±1,1 V permiten observar el efecto de la fuerza contraelectromotriz sin invertir la rueda.
- El [ensayo con inversiones](../datos/motor_cruces.csv) parte del reposo. Se reduce la amplitud a 0,7 V pico y ±0,12 V para que el par de Coulomb represente una fracción apreciable del par motor durante los cruces.

El banco verifica que la tensión, la corriente y la tensión resistiva permanecen dentro de los límites del ESCON. La velocidad se mide al final de la simulación con ruido aditivo gaussiano de desviación supuesta de 0,05 rad/s y cuantización al paso del encoder descrito en [fuentes](fuentes.md). El generador local usa la misma semilla para ambos ensayos. El [resumen](../resultados/id_ensayos.csv) registra el nivel de excitación, el pico de corriente y la relación señal a ruido calculada con la desviación de la velocidad real y el RMS del error de medida.

![Voltaje y velocidad al inicio de ambos ensayos](../resultados/id_entradas.png)

## Ajuste y contraste

Se ajusta con los primeros 42 s y se reserva el tramo final de 18 s. Los modelos lineales usan `iddata` y medias de entrada y salida del tramo de ajuste. El centrado separa el punto de operación de las variaciones pequeñas. Se conserva la banda completa de las mediciones para evitar alterar la dinámica rápida. El NARX y la caja gris usan unidades físicas y mantienen el cero de velocidad.

La [comparación lineal](../resultados/id_lineales.csv) incluye ARX con órdenes de uno a cuatro, ARMAX, OE y una función de transferencia discreta con dos polos y un cero. El porcentaje informado es $100(1-\|y-\hat y\|_2/\|y-\bar y\|_2)$ sobre el tramo reservado. La simulación recorre la entrada completa y llega al corte con su propio estado. FPE y AIC corresponden a la estimación. Los [residuos](../resultados/id_residuos.csv) son errores de predicción a un paso y se comprueban con autocorrelación y correlación frente a entradas anteriores en veinte retardos. Las bandas normales aproximadas usan una corrección de Bonferroni para las cuarenta comparaciones por modelo. La señal de entrada tiene memoria y estos intervalos son diagnósticos orientativos.

![Bode del mejor ajuste lineal y de la planta física muestreada](../resultados/id_bode.png)

El [NARX](../resultados/id_narx.csv) estima por mínimos cuadrados de simulación libre la recurrencia $\Delta y_{k+1}=a y_k + b\Delta y_k + c u_k + d u_{k-1} + e\tanh(y_k/s)$. Los coeficientes iniciales proceden de mínimos cuadrados a un paso. El ensayo final utiliza sus propias predicciones. La columna `RMSE_cero_rad_s` mide el error local cuando la velocidad medida está dentro de ±1 rad/s. La columna carece de observaciones en el régimen de giro positivo.

La [caja gris](../resultados/id_parametros.csv) estima en conjunto la constante de torque, la resistencia, la inercia, la fricción viscosa y el torque de Coulomb. Se parte de valores perturbados en ±30 %. Se fijan la inductancia, el arrastre y la regularización de Coulomb. En el ajuste se excluye el primer segundo de cada registro para reducir la influencia del estado inicial. La aproximación de covarianza agrupa los residuos y el Jacobiano en bloques de 0,5 s y construye intervalos aproximados de 95 % en escala logarítmica, condicionados a los parámetros fijos.

## Uso y límites del modelo identificado

En giro positivo, la [respuesta de frecuencia](../resultados/id_bode.csv) compara el motor linealizado y muestreado con ARMAX, el modelo con mayor ajuste en simulación libre. Para representar localmente el motor se prefiere OE. Su ajuste es prácticamente igual al de ARMAX, con menos parámetros y sin correlaciones fuera de banda en los retardos examinados.

Durante las inversiones, el NARX reduce el error cerca del reposo respecto del mejor ARX. La [validación temporal de la caja gris](../resultados/id_gris.csv) alcanza una precisión similar a la del NARX y respalda conservar la fricción de Coulomb en la simulación del control. La sensibilidad a la fricción viscosa de la rueda es baja. El mal condicionamiento del Jacobiano y la amplitud del intervalo de `b_w` desaconsejan sustituir su valor nominal. Para estimarlo mejor convendría medir también la corriente o registrar la desaceleración libre con el motor en circuito abierto.

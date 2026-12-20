# Linealización del cubo de reacción

## Familia de equilibrios

La rueda puede mantener una velocidad relativa constante $\omega_0$ porque el motor compensa la fricción. Para el estado ordenado como $(\theta,\dot\theta,\omega_w,i)$, el punto de operación y el voltaje de equilibrio son

$$x_0=(0,0,\omega_0,\tau_f(\omega_0)/K_t)^T,\qquad u_0=R i_0 + K_t\omega_0.$$

La aproximación $\dot{\delta x}=A\,\delta x+B\,\delta u$ usa desviaciones respecto de ese punto. Los seis equilibrios están dentro de los límites de voltaje y corriente del ESCON. Allí el puente tiene ganancia incremental unitaria. El modelo usa $K_e=K_t$ en unidades SI. Con $b_*=\tau_c \operatorname{sech}^2(\omega_0/\omega_s)/\omega_s+b_w+2c_d|\omega_0|$,

$$
A=\begin{bmatrix}
0&1&0&0\\
a&0&b_*/\bar I&-K_t/\bar I\\
-a&0&-b_* q&K_t q\\
0&0&-K_t/L&-R/L
\end{bmatrix},\quad B=(0,0,0,1/L)^T,\quad
a=\frac{mgd}{\bar I},\quad q=\frac{1}{I_w}+\frac{1}{\bar I}.
$$

En reposo, la regularización aporta $\tau_c/\omega_s=0{,}0246$ N m s/rad, unas 2321 veces la pendiente viscosa. Al separarse de cero ese aporte decae rápidamente. El polo de la rueda cambia de forma apreciable aunque el polo inestable gravitatorio apenas varíe. La [tabla de equilibrios](../resultados/lin_equilibrios.csv) incluye la pendiente total y su cociente respecto de $b_w$, los polos, el residuo del campo de velocidades y los errores máximos absolutos. La diferencia máxima entre polos analíticos y de Simulink es $6{,}67\times10^{-9}$ s$^{-1}$. El [gráfico de polos](../resultados/lin_polos.png) usa escalas independientes para separar los modos eléctrico y mecánicos.

## Verificación en Simulink

Desde la carpeta de MATLAB se ejecutan los comandos siguientes después de generar el modelo del cubo.

```matlab
Linealizacion.generar();
assertSuccess(runtests('test_linealizacion'));
```

Se copia el subsistema Planta en memoria para excitar el terminal del motor directamente, sin golpe ni dinámica del regulador. El subsistema conserva los bloques, las conexiones y la fricción de la planta del Avance 2. Se usa `findop` a 0 y 3000 rpm, fijando solo la velocidad de la rueda y partiendo de corriente y voltaje perturbados. En los otros puntos se proporciona directamente el equilibrio calculado. Al linealizar, Simulink puede permutar los estados internos $z$. La salida contiene los cuatro estados físicos $x=Cz$, por lo que se comparan $CA_sC^{-1}$ y $CB_s$ con las matrices analíticas.

Para la [comparación interactiva en Model Linearizer](https://www.mathworks.com/help/slcontrol/ug/linearize-simulink-model.html) se prepara el mismo sistema con `mdl=Linealizacion.modeloPlanta(); open_system(mdl)`. En Apps se selecciona Model Linearizer y se genera un diagrama de Bode con las entradas y salidas del modelo y el punto inicial. Al exportar el modelo lineal al espacio de trabajo se ejecuta `Linealizacion.compararApp(linsys1); close_system(mdl,0)`. El objeto exportado queda disponible para repetir la comparación por lotes.

## Rango de validez

El [barrido angular](../resultados/lin_rango.csv) recorre de 1° a 30° en pasos de 1°. El ensayo empieza en reposo, sin ruido, sesgo, retardo ni golpe. El modelo no lineal conserva el límite de tensión en ambos barridos y solo se activa o desactiva el límite de corriente. El modelo lineal corresponde a la primera variación en reposo y usa retenedor de orden cero y el mismo período de muestreo que el PID digital. Para compararlo se incluye la muestra actual en la integral del PID. El intervalo dura 0,5 s, suficiente para incluir la recuperación nominal, y se interrumpe en la primera muestra de apoyo de una cara.

$$e_{\mathrm{rel}}=100\,\frac{\operatorname{RMS}(\theta_{\mathrm{lin}}-\theta_{\mathrm{nl}})}{\operatorname{RMS}(\theta_{\mathrm{nl}})}.$$

En [lazo abierto](../resultados/lin_rango.png), con y sin límite de corriente, el error no supera el 10 % en los ángulos ensayados. Su máximo es 1,19 %. Los registros terminan antes para ángulos grandes. A 30° solo abarcan 0,122 s, por lo que ese resultado no garantiza una predicción precisa durante medio segundo.

Con el PID, el error supera el 10 % ya a 1° con ambos ajustes del límite. A ese ángulo el error RMS es 3,38° y el relativo alcanza el 1035,75 %. La inclinación de la planta no lineal se reduce mientras la predicción lineal diverge. La gran pendiente de la fricción alrededor del reposo solo se mantiene en una banda estrecha de velocidad. El modelo local la prolonga a todo el recorrido. La reducción del error relativo en los ensayos de mayor inclinación coincide con trayectorias truncadas al caer y con una mayor RMS de la referencia no lineal. No permite deducir un segundo rango de validez.

## Interpretación de estabilidad

En los seis puntos de la planta sin control hay un polo real positivo y ningún polo con parte real nula. El campo es continuamente diferenciable alrededor de esos puntos. Hartman-Grobman permite concluir inestabilidad local de la planta no lineal en cada uno. La conclusión es local y no determina un ángulo de recuperación.

Para el control muestreado se estudian los autovalores del mapa discreto. Si todos quedan estrictamente dentro del círculo unitario se concluye estabilidad asintótica local del equilibrio sin ruido. Un autovalor fuera del círculo implica inestabilidad incluso si existe también un modo unitario. Un polo en el origen continuo se representa como un modo en $z=1$ y rompe la hipótesis de hiperbolicidad. Si no hay modos exteriores y los de módulo uno son semisimples, la clasificación marginal corresponde al modelo lineal. Por sí sola no prueba estabilidad del sistema no lineal.

La [tabla de márgenes](../resultados/control_margenes.csv) compara los cuatro reguladores en coordenadas de desviación. En reposo, con la fricción completa, los cuatro presentan al menos un polo exterior al círculo unitario. En particular, el PID tiene tanto el modo libre en $z=1$ como un polo en $z=1{,}01185$. El veredicto marginal del Avance 1 se obtuvo con la planta viscosa. A 1000 rpm el PID conserva el modo libre y los demás polos son estables. Con lazo de rueda, LQR o LQI, todos los polos se sitúan dentro del círculo unitario a esa velocidad. Este cálculo supone que el punto de operación se sostiene con el voltaje de equilibrio y que la realimentación actúa sobre las desviaciones. La cuantización, el ruido y los límites activos requieren pruebas de trayectoria aparte.

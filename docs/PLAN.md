# Plan de trabajo: cubo de reacción

Actualizado el 14-dic-2026. Reemplaza al plan del satélite con rueda de reacción, que sigue disponible en el historial de git (rama `main`).

## 1. Reenfoque

El proyecto pasa del control de actitud de un satélite a la estabilización de un cubo que se equilibra sobre una de sus aristas con una rueda de reacción montada en su interior, como el Cubli de ETH Zürich [gajamohan12]. La física es la misma: un motor acelera la rueda y la reacción gira el cuerpo. La diferencia es que el cubo tiene gravedad y su equilibrio es inestable. Por eso es un péndulo invertido, un sistema que el curso ya trabajó en el HW2 y en la clase de linealización, y además tiene parámetros publicados que se pueden verificar [bobrow20].

**Alcance:** un eje, con el cubo apoyado en una arista y la rueda paralela a esa arista. El salto desde la cara (frenado brusco de la rueda) y el equilibrio sobre un vértice en tres ejes quedan como contexto y trabajo futuro.

**Subsistemas y flujo de variables:** controlador digital (mide $\theta$, $\dot\theta$, $\omega_w$, $i$; entrega el voltaje $u$) → motor DC sin escobillas ($u \to i \to \tau_m = K_t i$) → rueda ($\tau_m - \tau_f \to \omega_w$) → estructura (reacción $-\tau_m + \tau_f$ más gravedad $m g d \sin\theta \to \theta$) → sensores (IMU para $\theta$ y $\dot\theta$, Hall o encoder para $\omega_w$, corriente medida por el driver).

## 2. Modelo

Coordenadas generalizadas: inclinación $\theta$ del cubo y ángulo de la rueda relativo al cubo. Euler-Lagrange (verificado frente a bobrow20, ec. 11, y por prueba automática con el Jacobiano analítico):

$$\bar I\,\ddot\theta = m g d \sin\theta - K_t i + \tau_f(\omega_w) + \tau_d$$
$$I_w(\ddot\theta + \dot\omega_w) = K_t i - \tau_f(\omega_w)$$
$$L\,\dot i = u - R i - K_t \omega_w$$
$$\tau_f(\omega_w) = \tau_c \operatorname{sign}(\omega_w) + b_w \omega_w + c_d\,\omega_w|\omega_w|$$

- **Avance 1:** solo fricción viscosa, sin saturaciones salvo $|u| \le 24$ V; linealización en $\theta = 0$.
- **Avance 2:** fricción completa (Coulomb regularizada con tanh), saturación de voltaje, velocidad límite de la rueda por fuerza contraelectromotriz, ruido y sesgo de la IMU, muestreo de 2 ms, incertidumbre paramétrica (Monte Carlo).

## 3. Estrategia de control y argumento

| Controlador | Rol | Argumento |
|---|---|---|
| PID sobre $\theta$ | Obligatorio (A1 y A2) | Sintonía por asignación de polos sobre el modelo reducido $\bar I s^2 = m g d - \tau$: $\omega_n = 20$ rad/s, $\zeta = 0{,}7$, tercer polo en $-5$. Se verifica sobre el modelo completo de 4 estados. Ziegler-Nichols no aplica porque la planta es inestable en lazo abierto. |
| LQR discreto de 4 estados | Bonificación (A2) | Es la referencia más documentada en péndulos de rueda de reacción. Además corrige el defecto estructural del PID: incorpora la velocidad de la rueda y la corriente. Pesos por regla de Bryson. |
| MPC | Opcional (A2) | Maneja la saturación de voltaje y corriente de forma explícita. El curso ya lo mostró (clase 4), por lo que aporta menos a la bonificación. |
| Linealización por realimentación | Discusión | Es la propuesta de bobrow20 y muehlebach17 y amplía la región de atracción. Queda como trabajo futuro. |

**Hilo conductor:** el PID mide solo el ángulo, así que no ve la velocidad de la rueda. Los análisis lo muestran de forma consistente:

1. El lazo cerrado lineal con PID tiene un polo en $s = 0$ (la última fila de Routh vale cero), por lo que el sistema es marginalmente estable. La integral fija $\theta$, pero la velocidad de la rueda puede quedar en cualquier valor constante. En la simulación, después del golpe la rueda se queda girando a unas 1100 rpm.
2. Con un sesgo de 1° en la IMU, el PID lleva la rueda a su velocidad máxima en vacío (6680 rpm) en unos 4 s, pierde la capacidad de generar torque y el cubo cae. El LQR, que realimenta la velocidad de la rueda, encuentra el equilibrio real y se mantiene.
3. En Monte Carlo (200 corridas, ±10 % en masas, inercias y $R$; ±5 % en $K_t$; ±50 % en Coulomb; $\theta_0$ entre ±8°; sesgo con σ = 0,5°), el PID logra un 81,5 % de éxito y el LQR un 100 %.

Mejora prevista para el LQR en el A2: acción integral (LQI) o estimación del sesgo, porque con sesgo el LQR se estabiliza con la rueda girando a −2900 rpm y gastando 10 V de forma permanente.

## 4. Código y reproducibilidad

| Archivo | Contenido |
|---|---|
| `python/cubo.py` | Parámetros, modelo no lineal, linealización, Routh, PID, LQR, simulación por lotes (RK4 con control digital), métricas, figuras, `entrega1()` y `entrega2()` |
| `python/test_cubo.py` | 9 pruebas: equilibrio, Jacobiano numérico frente al analítico, polo inestable, Routh, asignación de polos, LQR estable, discretización y simulaciones con y sin control |
| `matlab/Cubo.m` | Traducción a MATLAB (clase con métodos estáticos), `dlqr`, márgenes con Control System Toolbox, `linearize` con Simulink Control Design, generador de `simulink/cubo.slx` y `validar()` |
| `matlab/test_cubo.m` | 10 pruebas, incluidas Simulink frente a MATLAB y `linearize` frente al Jacobiano |
| `simulink/cubo.slx` | Generado por `Cubo.construirSimulink`; no se edita a mano |
| `resultados/*.csv` | Métricas, márgenes (`margenes_matlab.csv`) y validación cruzada (`validacion.csv`) |
| `informe/figuras/` | `fig_a1_*`, `fig_a2_*` (Python), `fig_validacion`, `fig_simulink_*` (MATLAB) |

Ejecución: `cd python`, `python cubo.py` y `python -m pytest test_cubo.py`; después, en `matlab/`, `Cubo.validar()` y `runtests('test_cubo')`. Python, MATLAB y Simulink coinciden con errores de 1e-13 a 1e-9.

## 5. Tareas

### Avance 1 (entrega 14-dic-2026)

| ID | Tarea | Estado |
|---|---|---|
| A1.1 | Reunir fuentes y parámetros verificados | hecho (`docs/fuentes.md`) |
| A1.2 | Modelo no lineal, linealización y análisis de estabilidad en lazo abierto (polos, Routh) | hecho |
| A1.3 | PID por asignación de polos; Routh, Bode, Nyquist y márgenes; simulación con golpe | hecho (MF 74,2° a 33 rad/s; ganancia mínima 0,308) |
| A1.4 | Traducir a MATLAB y montar Simulink | hecho y validado contra Python |
| A1.5 | Redactar el informe sobre la plantilla LaTeX | hecho en `informe/main.tex` |
| A1.6 | Esquema del cubo y diagrama de subsistemas | hecho en TikZ; falta opcionalmente una foto citada del Cubli |
| A1.7 | Compilar con XeLaTeX y revisar extensión | pendiente: no hay distribución LaTeX en el equipo |

### Avance 2 (27-dic-2026)

| ID | Tarea | Estado |
|---|---|---|
| A2.1 | Incorporar el feedback del A1; problemática y objetivos (un verbo por objetivo) | pendiente |
| A2.2 | Modelo con fricción completa, saturación, ruido y sesgo | hecho en Python |
| A2.3 | Linealización con Model Linearizer en Simulink y comparación con el Jacobiano | pendiente |
| A2.4 | System ID opcional: ARX del subsistema motor-rueda con datos simulados | pendiente |
| A2.5 | LQR (bonificación) y comparación con el PID bajo las mismas métricas | hecho en Python |
| A2.6 | LQI o estimación de sesgo; MPC opcional | pendiente |
| A2.7 | Monte Carlo y tabla de métricas (ITAE, IAE, ISE, Mp, ts, tr, MSE, VRMS, tasa de éxito) | hecho en Python |
| A2.8 | Discusión, conclusiones, SIL/HIL como trabajo futuro; al menos 12 referencias | pendiente |

## 6. Preguntas abiertas

- ¿El profesor aprobó el cambio de sistema? Conviene avisarle del reenfoque.
- Datos de portada: RUT y correo de cada integrante (Cesar Olivares Lavalovich, Daniel González Iturra, Simón García-Huidobro Vergara).
- Límite de corriente del driver: definir un driver real o declararlo como supuesto.

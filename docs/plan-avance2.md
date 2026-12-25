# Plan entrega 2: cubo de reacción (Avance N°2)

> Plan histórico de la rama de partida. Los ensayos terminados y materiales para el informe están en el [resumen del Avance 2 integrado](../resultados/avance2/README.md).

**Proyecto:** estabilización de un cubo sobre una arista con rueda de reacción (Cubli de un eje).
**Equipo:** César Olivares Lavalovich (C), Daniel González Iturra (D), Simón García-Huidobro Vergara (S).
**Fuentes del plan:** enunciado del Avance 2 y planilla de notas y rúbricas (Drive del ramo), `docs/PLAN.md`, `docs/fuentes.md`, `informe/main.tex`, `python/cubo.py`, `matlab/Cubo.m`, `resultados/*.csv`, el historial de git y una pasada del script de revisión de la skill de código limpio sobre el repo.

Este plan es una **secuencia**: no tiene fechas ni horas, solo el orden en que hay que hacer las cosas y qué tiene que estar listo antes de pasar a lo siguiente. Cada tarea tiene un ID (p. ej. `2.3`), un responsable propuesto, lo que **requiere** antes de empezar, los pasos como casillas, el entregable y un **indicador de término** (IT): la condición que se puede comprobar para decir que la tarea está lista. Entre fases hay una **puerta**: no se pasa a la fase siguiente sin cumplirla. Las tareas de código llevan entre corchetes las reglas de la sección 4 que más aplican (p. ej. `[H1][H2]`).

## Estado actual (rama `a2/puerta3`)

Las casillas marcadas se comprobaron contra el código y los CSV; cada tarea avanzada tiene una línea **Estado** con sus números. Python pasa 27 tests y MATLAB 36, y `CuboSimulink.validar()` pasa con los casos nuevos.

- **Fases 0 y 1:** cerradas.
- **Fase 2:** lista, salvo anotar PWM y zona muerta como supuestos (2.4) y llevar al informe las capturas de Simulink del A2 (2.8).
- **Fase 3:** lista, salvo el paso manual de Model Linearizer (3.1). Lo tiene que hacer una persona en MATLAB; los comandos están en 3.1.
- **Fase 4:** lista.
- **Fase 5:** lista. Quedan opcionales el estimador de sesgo (5.7) y el MPC (5.8).
- **Fase 6:** a medias. Faltan los escenarios E4 a E7, el Monte Carlo en MATLAB con N de 500 o más, las figuras de envolvente y de caja, la carpeta única de figuras y `informe/valores.tex`.
- **Fases 7 a 10:** sin empezar. El informe todavía tiene solo el texto del Avance 1.

**Siguiente paso:** 3.1 (Model Linearizer) y, en paralelo, los escenarios E4 a E7 de 6.1. Con eso se cierra la Puerta 3 y se sigue con 6.2 a 6.7.

---

## 1. Resumen

**Dónde estamos.** El Avance 1 está entregado: modelo no lineal de 4 estados por Euler-Lagrange, linealización, Routh, Bode y Nyquist, PID por asignación de polos, Simulink y validación cruzada Python, MATLAB y Simulink con errores de 1e-16 a 1e-9. Parte del Avance 2 ya existe **solo en Python**: fricción completa, sesgo y ruido de la IMU, LQR discreto, comparación con el PID y Monte Carlo de 200 corridas (PID 81,5 % de éxito, LQR 100 %).

**Qué falta para el 7,0 más la bonificación:**

1. **Reestructurar el informe** según el orden obligatorio: Introducción, Identificación de problemas, Objetivos, Modelación avanzada, Diseño de control, Simulación, Discusión y Conclusiones.
2. **Hacer realista el actuador.** Hoy no hay límite de corriente: el PID pide **20,3 A** y el LQR **23,9 A** de pico, y el motor tiene **2,36 A** nominales.
3. **Agregar el componente *data-driven***: System ID (ARX, ARMAX u OE, NARX y caja gris) del subsistema motor-rueda.
4. **Linealizar en varios puntos de operación** y usar el Model Linearizer de Simulink, que el enunciado nombra.
5. **Re-sintonizar el PID con un criterio** y **cerrar la bonificación** con LQR y LQI sobre la velocidad de la rueda.
6. **Llevar la simulación a MATLAB/Simulink** (Monte Carlo, escenarios y figuras).
7. **Pasar de 8 a 14 o más referencias verificadas** y **cuadrar el informe en 12 a 15 páginas**.
8. **Dejar el código sin los errores que ya nos marcaron**: tests sin comentario, funciones sin comentario de intención, números mágicos repetidos y documentos de proceso dentro del repo (sección 4). Esta vez **los comentarios van en español**.

**Ruta crítica:** limpieza del código del A1 (fase 1), límite de corriente (2.1), re-sintonía de los controladores (fase 5), escenarios y Monte Carlo (fase 6), figuras y tablas, redacción de Simulación y Discusión, y revisión final (fases 8 y 9). Todo lo demás puede avanzar en paralelo con ella (sección 7).

---

## 2. Lo que ya está hecho (inventario con evidencia)

| Componente | Estado | Evidencia en el repo | Sirve para el A2 tal cual |
|---|---|---|---|
| Parámetros verificados (cubo de Bobrow 2020, motor maxon EC 45 flat 251601) | Hecho | `docs/fuentes.md` §3, `Parametros` en `python/cubo.py` | Sí, falta agregar el driver |
| Modelo no lineal de 4 estados $[\theta,\dot\theta,\omega_w,i]$ | Hecho | `derivadas()` en Python y MATLAB | Sí |
| Fricción completa (Coulomb con tanh, viscosa, arrastre) | Hecho en Python, MATLAB y Simulink | `friccion()`, subsistema `Friccion` en `cubo.slx` | Sí |
| Saturación de voltaje de ±24 V | Hecho | `np.clip` en `simular()`, bloque `Saturacion` | Sí |
| Sesgo y ruido en el $\theta$ medido | Hecho | `simular(sesgo, ruido_std)`, subsistema de sensores en Simulink | Parcial: no modela el giroscopio ni el encoder |
| Linealización (diferencias centrales, Jacobiano analítico, `linearize`) | Hecho | `linealizar()`, `test_cubo.py`, `validacion.csv` (error de 4e-14) | Parcial: un solo punto de operación |
| Routh, polos, Bode, Nyquist, márgenes | Hecho | `estabilidad_a1.csv`, `margenes_matlab.csv` (MF 74,2°, MG 2,69 dB) | Sí, hay que repetirlo para los controladores nuevos |
| PID por asignación de polos ($\omega_n=20$, $\zeta=0{,}7$, $p_3=-5$) con antienrollamiento | Hecho | clase `PID` | Hay que re-sintonizarlo con el límite de corriente |
| LQR discreto (Bryson: 1°, 0,5 rad/s, 300 rad/s, 10 A) | Hecho en Python y MATLAB | clase `LQR`, `Cubo.lqrDiscreto` | Hay que re-sintonizarlo |
| Monte Carlo de 200 corridas | **Solo en Python** | `montecarlo_a2.csv`, `fig_a2_montecarlo.png` | Hay que pasarlo a MATLAB/Simulink |
| Métricas tr, ts, Mp, IAE, ISE, ITAE, MSE, VRMS, ω máx, i máx, éxito | Hecho | `metricas()` | Faltan la energía, la corriente RMS y el intervalo de confianza |
| Simulink generado por código | Hecho | `Cubo.construirSimulink`, `simulink/cubo.slx` | Faltan los bloques del A2 |
| Validación cruzada Python, MATLAB y Simulink | Hecho (5 casos) | `validacion.csv` | Hay que extenderla a los casos nuevos |
| Pruebas automáticas | 9 en Python, 10 en MATLAB | `test_cubo.py`, `test_cubo.m` | Faltan los comentarios de los tests (4.3) y las pruebas de lo nuevo |
| Comentarios de las funciones de MATLAB | Hecho: cada función de `Cubo.m` tiene su comentario | `matlab/Cubo.m` | Sí, es el estándar a copiar en Python |
| Informe A1 en LaTeX (plantilla Fancy Analysis Report) | Hecho, compilado | `informe/main.tex`, `main.pdf` | Base para reestructurar |

**Compromisos que el informe A1 dejó escritos** (conclusiones de `main.tex`): fricción completa, ruido y sesgo de los sensores, LQR discreto de 4 estados, una **variante integral para el sesgo**, comparación con las mismas métricas y Monte Carlo sobre la incertidumbre de parámetros. El supuesto "corriente sin límite: el límite se fijará al elegir el driver" **también quedó prometido**.

**Herramientas comprobadas en el equipo de César:** Python 3.12.4 con numpy, scipy y matplotlib (**falta `pytest`**); MATLAB R2025a; MiKTeX con `xelatex` y `latexmk`. Falta confirmar la licencia de System Identification Toolbox (0.3).

---

## 3. Qué exige el Avance 2

### 3.1 Requisitos del enunciado

| # | Requisito | Sección del informe | Estado | Brecha | Tareas |
|---|---|---|---|---|---|
| R1 | Estructura obligatoria en el orden dado | Todo | Falta | El informe sigue el orden del A1 | 7.1 |
| R2 | Introducción: sistema, componentes, problemática real, paso de lo lineal a lo no lineal o *data-driven* | 1 | Parcial | Falta el párrafo de transición | 7.2 |
| R3 | Problemática: fricción, saturación, zona muerta, incertidumbre, dinámica no modelada, límites de la caja blanca; justificar System ID o no linealidades | 2 | Falta | Sección nueva | 7.3 |
| R4 | Objetivo general con **un solo verbo** en infinitivo | 3 | Falta | Nuevo | 7.4 |
| R5 | Objetivos específicos medibles, **un verbo cada uno** | 3 | Falta | Nuevo | 7.4 |
| R6 | Modelación avanzada: *data-driven* (preprocesamiento, estructura justificada) **o** no lineal (fricción, saturación, Jacobiano o **Model Linearizer**) | 4 | Parcial | Faltan la corriente, los sensores, el Model Linearizer y el System ID | fases 2, 3 y 4 |
| R7 | Supuestos y limitaciones que el modelo **aún conserva** | 4 | Parcial | Tabla del A1 desactualizada | 7.5 |
| R8 | Selección de parámetros: fuentes, valores típicos, muestreo continuo o discreto, dataset | 4 | Parcial | Faltan el driver, la justificación de $T_s$ y el dataset | 2.1, 4.1, 7.5 |
| R9 | PID sobre el modelo avanzado con el método de sintonía explicado | 5 | Parcial | Re-sintonizar y justificar por qué no Ziegler-Nichols | 5.1 a 5.4 |
| R10 | Simulación en **MATLAB/Simulink** | 6 | Parcial | El Monte Carlo y los escenarios del A2 están solo en Python | fase 6, 2.8 |
| R11 | Métricas ts, tr, Mp, MSE, IAE, ISE, ITAE | 6 | Listo | Recalcular con el modelo nuevo | 6.2 |
| R12 | Discusión: modelo avanzado frente al lineal del A1 | 7 | Falta | Falta un análisis cuantitativo | 3.3, 7.8 |
| R13 | Discusión: robustez del PID ante las no linealidades | 7 | Parcial | Faltan el límite de corriente, el retardo y los márgenes por punto de operación | 5.10, fase 6 |
| R14 | **Bonificación:** controlador avanzado justificado, sintonizado y comparado con el PID | 5 y 6 | Parcial | LQR listo en Python; faltan el LQI, Simulink y la comparación final | 5.5 a 5.9 |
| R15 | Conclusiones coherentes con los objetivos y trabajo futuro con **SIL/HIL** | 8 | Falta | Nuevo | 7.9 |
| R16 | **12 o más referencias científicas** en formato IEEE | Referencias | Falta (hay 8) | Meta de 14 a 16 | 7.10 |
| R17 | PDF en LaTeX, **12 a 15 páginas** sin portada ni referencias | Todo | Parcial | Cuadrar el presupuesto de páginas | 8.1 |
| R18 | Ecuaciones, **diagramas de bloques Simulink**, tablas comparativas, respuestas temporales | Todo | Parcial | Regenerar el Simulink con los bloques del A2 | 2.8, 6.6 |
| R19 | Simulaciones **reproducibles** | Anexo | Listo | Extender el script de reproducción | 9.3 |
| R20 | **Incorporar el feedback del Avance 1** y reestructurar | Anexo | Falta | La nota del A1 no aparece aún en la planilla | 0.7, 0.8 |

### 3.2 Rúbrica (7,0 puntos) y dónde se pierden puntos

| Criterio | Pts | Qué exige para el máximo | Riesgo actual | Qué lo asegura |
|---|---|---|---|---|
| Formato | 0,5 | Orden, redacción clara, figuras y ecuaciones bien presentadas | Medio: el HW2 tuvo frases duplicadas | 8.3 y 8.5 |
| Cumplimiento de la propuesta | 1,5 | Las 8 secciones completas y en orden | **Alto**: faltan Identificación, Objetivos y Discusión | 7.1 al inicio de la fase 7 |
| Modelación avanzada | 2,0 | No linealidad bien fundamentada, Euler-Lagrange, **subsistemas (motor, actuadores, planta) con flujo de variables claro**, citas | Medio: faltan el driver y los sensores como subsistemas | fase 2, 7.6 |
| Controlador + bonificación | 1,5 + bono | Sintonía justificada, **diagramas Simulink incluidos y coherentes con el modelo** | **Alto**: el Simulink no tiene los controladores nuevos | 2.8, 5.9 |
| Simulación y resultados | 1,5 | **ITAE, IAE, sobrepaso, VRMS, tasa de éxito**, gráficos, **error de Monte Carlo**, comparativas | Medio: falta la envolvente del error de Monte Carlo | 6.4, 6.6 |

**Feedback del curso que ya conocemos y que aplica** (`docs/fuentes.md` §1): criterio de diseño explícito para cada ganancia; hilo conductor, sin preguntas del enunciado como títulos; la misma planta y los mismos parámetros en todo el informe; citar toda imagen ajena; revisar frases duplicadas; **encabezado de código actualizado y comentarios que expliquen por qué se tomó cada decisión** (Quiz 2); **que lo que el texto dice que se usa se use de verdad en el código** (Quiz 1, el punto de 3,25 V); distinguir error numérico, error de modelo y límites de generalización; clasificar la estabilidad; proponer SIL/HIL.

---

## 4. Reglas de código del proyecto (para no repetir los errores nunca más)

Estas reglas vienen de la skill de código limpio de César: las **reglas de la casa (H)**, aprendidas en revisiones reales de profesores, y el método de *Código Limpio* (Robert C. Martin). Las reglas de la casa mandan sobre todo lo demás. Aquí están adaptadas a este proyecto (Python, MATLAB, Simulink y LaTeX). Se citan por su código (`[H2]`, `[G25]`) en las tareas, en las revisiones entre nosotros y en los mensajes de los PR.

### 4.1 Idioma y caracteres (adaptación de H8 para este proyecto)

La skill pide todo en inglés, pero **en este proyecto se comenta en español**, porque así lo decidió el equipo y así está escrito el repo desde el A1. Queda así:

| Qué | Idioma | Caracteres |
|---|---|---|
| Comentarios, docstrings y encabezados de archivo (Python y MATLAB) | **Español** | **Sin tildes ni ñ** (ASCII), como ya están `cubo.py` y `Cubo.m`: evita problemas de codificación entre equipos y versiones de MATLAB |
| Identificadores (funciones, clases, variables) | Español, como el código actual (`derivadas`, `simular`, `Parametros`) | ASCII |
| Texto visible de figuras y Simulink (ejes, leyendas, anotaciones) | Español | Se permiten `°`, tildes y símbolos, porque es texto de la interfaz |
| Documentación (`README.md`, `docs/`) | Español | Se permiten tildes |
| Mensajes de commit y de los PR | Libre: el repo es de uso interno del grupo (4.10) | Libre |
| Informe LaTeX | Español | Lo que pida LaTeX |

Unidades en los nombres de las variables físicas que no son notación del modelo: `t_final_s`, `duracion_s`, `torque_Nm`, `I_max_A`, `w_max_rpm`. Dentro de las ecuaciones se usa la notación del informe (`theta`, `w`, `K_t`), y el comentario cita la ecuación que se implementa.

### 4.2 Un comentario en cada función, con intención [H1]

- **Toda función, método y clase lleva un comentario o docstring corto que diga para qué existe y por qué es así.** Incluye los métodos privados y los de una línea (un comentario arriba de un grupo de métodos de una línea basta), las funciones locales de MATLAB y los subsistemas de Simulink (como anotación).
- **Intención, no mecánica.** La prueba: si se borra el código y queda solo el comentario, ¿se entiende por qué existía? Si solo se entiende qué hacía, el comentario es mecánico.
- **Funciones largas separadas en bloques**, con un comentario por bloque que diga qué resuelve. Si hay más de dos bloques, considerar partir la función.
- **Docstring de módulo de 1 a 3 líneas.** El uso y los detalles largos van al `README.md` o a `docs/`.
- **Constantes con su porqué** cuando el valor no es obvio.

Ejemplo bueno (Python):

```python
def actuador(u, x, p):
    """Voltaje que llega al motor despues del driver. Recorta la corriente como un driver real:
    sin este limite el PID del Avance 1 pedia 20 A, mas de ocho veces la corriente nominal."""
```

Ejemplo malo: `"""Satura el voltaje y lo devuelve."""` (dice qué hace, no por qué existe).

Ejemplo bueno (MATLAB):

```matlab
function u = actuador(u, x, p)
    % Voltaje despues del driver: limita la corriente a I_max porque el motor no soporta
    % los picos de 20 A que pedia el PID sin limite (ver docs/fuentes.md, driver).
```

### 4.3 Cada test dice qué evalúa y por qué [H2]

- **Cada test empieza con su propio comentario `#` (Python) o `%` (MATLAB)** que diga **qué evalúa y qué fallo del programa atraparía**. No basta el nombre del test ni el comentario del grupo.
- Cada archivo de test empieza diciendo qué protege; los tests se agrupan por tema con un comentario por grupo.
- Los tests parametrizados explican qué tienen en común los casos; los casos raros llevan su nota en la línea.
- Las funciones auxiliares de los tests (como `jacobiano_analitico`) también se comentan: qué simulan y para qué.

```python
def test_limite_de_corriente_nunca_se_supera():
    # Evalua que |i| no pase de I_max con el golpe de E2: si el limitador fallara, las
    # metricas volverian a suponer un driver que entrega 20 A y que no existe.
```

```matlab
function testLimiteDeCorriente(tc)
% Evalua que |i| no supere I_max con el golpe de E2: si fallara, el LQR volveria a usar
% corrientes de 24 A que el driver elegido no entrega.
```

### 4.4 Los comentarios se verifican contra el código [H3]

- Cada afirmación de un comentario nuevo o tocado se comprueba: valores, límites, ejemplos, referencias a archivos y a secciones del informe, y comportamiento.
- **Sin números volátiles** en comentarios ni en documentos: nada de "9 pruebas", "390 líneas" o "error de 1e-13" escrito a mano. Las cifras de resultados salen de los CSV.
- Lo mismo vale para el informe: **lo que el texto dice que el código usa, el código lo usa** (el error del Quiz 1).

### 4.5 Señales de vibe coding prohibidas [H4]

No pueden aparecer en código, comentarios ni documentación del repo:

- Emojis, rayas largas, flechas usadas como prosa (también `->` y `=>` fuera del código), caracteres de recuadro y separadores decorativos (`# ======`, `% ------`).
- `TODO`, `FIXME`, `XXX` y código comentado (tampoco en `main.tex`: lo pendiente va en este plan, no en el código).
- Adjetivos de folleto: robusto como adorno, integral, potente, elegante, de vanguardia (en el informe, "robustez" se usa solo en su sentido técnico de control).
- Comentarios que narran (`# Paso 1:`, `# Aqui calculamos...`, `# Esta funcion...`).
- **Opciones, banderas o parámetros que ningún escenario usa.** Cada no linealidad que se agregue tiene que activarse en al menos un escenario de la fase 6; si no, va como supuesto en el informe y no como código.
- Archivos diminutos de una función o una constante, y `__init__.py` vacíos.
- **Planes, bitácoras y documentos de proceso dentro del repo.** Este archivo y `docs/PLAN.md` son documentos de proceso (ver 0.6 y la decisión 9).
- Dos implementaciones de lo mismo sin un propósito declarado. Python y MATLAB se mantienen los dos (decidido, ver 4.12), con su propósito escrito.
- Dependencias de terceros enteras para usar una función [H11].

### 4.6 Validación solo en los bordes [H5]

- Los bordes de este proyecto son: los CSV que MATLAB lee de Python (`validacion_python.csv`), los datasets de `datos/` y la entrada de parámetros por la línea de comandos si se agrega. Ahí se valida con mensajes que digan qué corregir.
- **Adentro no se vuelve a validar**: nada de `isinstance`, `assert` o `validateattributes` sobre datos propios que ya vienen de `Parametros`.
- Lo que protege algo físico no es validación, es modelo: la saturación de voltaje, el límite de corriente y el ángulo de caída de 45° se quedan, con un comentario que diga qué representan.

### 4.7 Alcance de la entrega y código heredado [H6]

- **El PR del Avance 2 entrega solo lo que pide el Avance 2.** Nada de adelantar la entrega final (salto desde la cara, 3D) ni herramientas que nadie pidió.
- **Lo que se reemplaza se borra.** Si el LQI reemplaza un código viejo, el viejo sale; si una función se divide, no quedan las dos versiones.
- **Diff legible:** medirlo con `git diff --stat main...avance2` y separarlo en programa, tests, documentación e informe.
- **Nombres honestos:** no llamar "control robusto" a un LQR ni "identificación" a un ajuste de curvas sin validación.

### 4.8 Tamaño y forma de los archivos [H7]

- Ni diminutos ni gigantes: tope de unas **400 líneas por archivo**. `python/cubo.py` ya tiene 390 y con el A2 lo pasa, y `matlab/Cubo.m` tiene 340 y mezcla modelo, control, construcción de Simulink y validación.
- División propuesta (tarea 1.7), por responsabilidad:
  - Python: `modelo.py` (parámetros, dinámica, actuador, sensores, linealización), `control.py` (PID, LQR, LQI), `simulacion.py` (simulador, métricas, escenarios, Monte Carlo), `figuras.py` (gráficos del informe), `entrega.py` (punto de entrada: arma los objetos una vez y corre A1 y A2), `test_modelo.py` y `test_control.py`.
  - MATLAB: `Cubo.m` (modelo y control), `CuboSimulink.m` (construcción, validación e imágenes), `Identificacion.m` (System ID), `test_cubo.m` y `test_identificacion.m`.
- Estilo parejo: el mismo formato de docstring en todo Python y el mismo formato de comentario de función en todo MATLAB.

### 4.9 Documentación honesta [H9]

- Cada documento que se toca se compara con el código actual: nombres de funciones, archivos, comandos y valores por defecto.
- **Separar lo probado de lo no probado.** Aquí todo es simulación: el informe y el README dicen "validado en simulación (Python, MATLAB y Simulink)" y "no probado en un prototipo físico". La identificación de sistemas usa datos simulados y se dice así.

### 4.10 Git (uso interno del grupo)

El repositorio es interno: lo que se evalúa es el informe. Por eso no hay reglas sobre la autoría ni sobre los mensajes de commit (la regla H10 de la skill no aplica aquí). Se mantiene solo lo que protege el trabajo del grupo:

- Nunca trabajar directo en `main`: se trabaja en `avance2` y sus ramas.
- Los tests en verde antes de fusionar a `avance2`.

### 4.11 Bibliotecas [H11]

- La biblioteca estándar primero (`dataclasses`, `csv`, `pathlib`, `argparse`, `logging`). Las de terceros se limitan a numpy, scipy, matplotlib y pytest, fijadas en `python/requirements.txt`.
- En MATLAB, solo las toolboxes que se usan, listadas en el README: Control System, Simulink Control Design, System Identification y, si se hace el MPC, Model Predictive Control.

### 4.12 Python y MATLAB a la vez, con un propósito declarado [H4, G5]

**Decidido: se mantienen los dos.** El proyecto tiene el mismo modelo en Python y en MATLAB **a propósito**: la validación cruzada es un resultado del informe (tabla de verificación del A1). Para que no se lea como duplicación sin control:

- El propósito se declara en una línea en el README y en el encabezado de cada archivo ("implementacion de referencia que verifica a la de MATLAB" o al revés).
- **Una sola fuente de verdad por lenguaje** para cada número de diseño: hoy las ganancias del PID `(20, 0.7, 5)` aparecen tres veces en `cubo.py` (líneas 248, 317 y 361) y dos en `Cubo.m` (147 y 310), y los pesos del LQR `[1 DEG, 0.5, 300, 10]` dos veces en `cubo.py` y una en `Cubo.m`. Van a constantes con nombre y con su porqué [G5][G25].
- Python y MATLAB tienen que coincidir siempre, y la prueba de validación lo comprueba. Ninguna funcionalidad nueva queda en un solo lenguaje sin decirlo.

### 4.13 Todo código generado con IA se revisa línea por línea [H12]

- Generar con IA está permitido; **subirlo sin leerlo, no**. Quien hace el commit leyó el archivo entero, lo ejecutó y corrió los tests.
- Antes de cada push a `avance2` se corre la revisión final (9.2).

### 4.14 Principios de *Código Limpio* que más aplican aquí

| Código | Regla | Cómo se ve en este proyecto |
|---|---|---|
| N1 | Nombres que revelan intención, con unidades | `fila()` pasa a `fila_csv()`; `patada()` documenta el torque en N m y la duración en s |
| G25 | Números mágicos a constantes con nombre y porqué | Ganancias, pesos de Bryson, dispersiones del Monte Carlo, el `1e-12` de `routh()` |
| G5 | Sin duplicación | Ganancias y pesos definidos una vez por lenguaje |
| G19 | Variables explicativas | La línea de `ts` en `metricas()` se parte en pasos con nombre |
| G12 | Sin desorden | Las cuatro etapas del RK4 en líneas separadas en vez de cuatro sentencias con `;` |
| F1, F3 | Pocos argumentos, sin banderas | `simular()` recibe un objeto `Escenario` en vez de ocho argumentos sueltos |
| G30 | Una sola cosa por función | `entrega2()` hoy simula, grafica, calcula métricas, corre el Monte Carlo y guarda CSV: se separa |
| G22 | Dependencias lógicas explícitas | La prueba de validación compara las ganancias de Python y de MATLAB |
| T5 | Condiciones de borde probadas | Rueda cerca de $\omega=0$ (Coulomb), corriente en el límite, cubo a 45° |
| E1, E2 | Compilar y probar en un paso | Un script de reproducción para todo (9.3) |
| Kent Beck | Las cuatro reglas del diseño simple | Pasa las pruebas, sin duplicación, expresa la intención, mínimas clases y funciones |

### 4.15 Deuda de código encontrada en el repo actual

Resultado del script `revision_final.py` de la skill más una lectura del código. La fase 1 la paga antes de agregar nada nuevo.

| Código | Dónde | Problema | Solución |
|---|---|---|---|
| H2, T10 | `python/test_cubo.py`, los 9 tests (líneas 17 a 64) | Ningún test tiene comentario de qué evalúa | Un comentario `#` al inicio de cada uno con qué evalúa y qué fallo atraparía |
| H2 | `matlab/test_cubo.m` | Los tests dicen qué evalúan, pero no qué fallo atraparían | Completar cada comentario con el porqué |
| H1 | `python/cubo.py`: `PID.__init__`, `reiniciar`, `voltaje`, `_a_voltaje` (110 a 129), `LQR.__init__`, `reiniciar`, `voltaje` (141 a 152), `figura` (217) | 8 funciones y métodos sin comentario de intención | Comentario de intención en cada uno (en los métodos de una línea, uno por grupo) |
| H1 | `python/cubo.py:1` | Docstring de módulo de 7 líneas | Dejarlo en 1 a 3 líneas; el uso pasa al README |
| G5, G25 | `cubo.py` 248, 317, 318, 361; `Cubo.m` 147, 310 | Ganancias y pesos repetidos como números sueltos | Constantes con nombre y su criterio de diseño |
| G25 | `entrega2()` | Dispersiones del Monte Carlo (0,1; 0,05; 0,5; 8°; 0,5°) como números sueltos | Una tabla de incertidumbre con nombre y la fuente de cada valor |
| G25 | `routh()` | `1e-12` sin explicación | Constante con nombre y la razón (reemplazo del pivote cero, método épsilon) |
| G19 | `metricas()`, línea de `ts` | Expresión críptica en una línea | Variables explicativas |
| G30 | `entrega1()`, `entrega2()` | Funciones que hacen cinco cosas | Separar simular, medir, graficar y guardar |
| H7 | `cubo.py` (390 líneas), `Cubo.m` (340 líneas) | Cerca del tope y mezclan responsabilidades | División de 4.8 |
| H4, H3 | `docs/PLAN.md` | Documento de proceso dentro del repo, con números volátiles ("9 pruebas"), una flecha en la línea 11 y la tarea A1.7 desactualizada | Decisión 9: sacarlo del repo o dejar solo la parte técnica en el README |
| Bien hecho | `matlab/Cubo.m` | Cada función tiene su comentario, y varios dicen el porqué (p. ej. `pidPolos`, `simular`) | Es el estándar a copiar |

---

## 5. Arquitectura del informe del Avance 2

Presupuesto de **14 páginas de cuerpo** (dentro de 12 a 15, con una de holgura). "Selección de parámetros" va como subsección de Modelación para respetar las 8 secciones obligatorias.

| § | Sección | Págs. | Contenido mínimo | Figuras y tablas |
|---|---|---|---|---|
| 1 | Introducción | 1,0 | Cubli y su contexto; componentes; por qué el modelo lineal del A1 no basta; hoja de ruta | Esquema del cubo (TikZ) |
| 2 | Identificación de la problemática y posibles soluciones | 1,5 | Cinco desafíos con números del proyecto: equilibrio inestable (polo en $+8{,}13$ s$^{-1}$); no linealidades (Coulomb, saturación de voltaje y de corriente, velocidad máxima por fuerza contraelectromotriz); sensores (sesgo, ruido, cuantización); incertidumbre paramétrica; límites de la caja blanca. Para cada uno, la solución y la sección donde se trata | Tabla: problema, efecto, solución, sección |
| 3 | Objetivos | 0,5 | Uno general y seis específicos, un verbo cada uno (5.1) | |
| 4 | Modelación avanzada | 3,5 | Subsistemas y flujo de variables (controlador, driver, motor, rueda, estructura, sensores); ecuaciones con todas las no linealidades; **selección de parámetros**; linealización en varios puntos, Jacobiano y Model Linearizer; **System ID** del motor-rueda; modelo no lineal frente al lineal; supuestos vigentes | Diagrama de subsistemas; tabla de parámetros; tabla de no linealidades; Simulink de la planta; polos frente a $\omega_0$; ajuste ARX y NARX; error lineal frente a no lineal; supuestos |
| 5 | Diseño de control | 3,0 | PID (asignación de polos, por qué no Ziegler-Nichols, optimización del ITAE, antienrollamiento, discretización); su defecto estructural; PID con lazo de rueda; **LQR**; **LQI sobre $\omega_w$**; márgenes; implementación en Simulink | Tabla de ganancias y criterio; Simulink del controlador; Bode y Nyquist; tabla de márgenes |
| 6 | Simulación y validación | 2,5 | Matriz de escenarios; definición de las métricas y del criterio de éxito; resultados; Monte Carlo con N justificado e intervalos de confianza; validación Python, MATLAB y Simulink | Respuestas comparadas; sesgo; región de atracción; envolvente del Monte Carlo; diagramas de caja; tabla maestra; tabla de Monte Carlo; tabla de validación |
| 7 | Discusión y análisis | 1,5 | Avanzado frente al lineal del A1; robustez del PID ante cada no linealidad; PID frente a LQR y LQI; error numérico, error de modelo y límite de generalización; amenazas a la validez | Tabla: qué no linealidad afecta a qué controlador |
| 8 | Conclusiones y trabajo futuro | 0,5 | Una conclusión por objetivo; SIL, PIL y HIL; banco de identificación con el prototipo; linealización por realimentación; equilibrio 3D | |
| | Referencias | | 14 a 16, en IEEE | |
| A | Anexo: trazabilidad del feedback del A1 | fuera del conteo | Observación, cambio realizado y dónde se ve | |
| B | Anexo: reproducción | fuera del conteo | Comandos, versiones, semillas | |

Si se pasa de 15 páginas, se recorta primero la §1 y después se mueve al anexo la comparación lineal frente a no lineal.

### 5.1 Propuesta de objetivos (se valida en 7.4)

- **General:** *Diseñar* un controlador que mantenga el cubo de reacción en equilibrio sobre su arista bajo las no linealidades del actuador, los errores de los sensores y la incertidumbre de parámetros, a partir de un modelo no lineal validado con identificación de sistemas.
- **Específicos:**
  1. *Incorporar* al modelo de Euler-Lagrange las no linealidades del actuador y de los sensores.
  2. *Linealizar* el modelo en la familia de equilibrios con la rueda girando, de forma analítica y con Model Linearizer.
  3. *Identificar* el subsistema motor-rueda con estructuras ARX, OE y NARX y con un modelo de caja gris.
  4. *Sintonizar* un PID sobre el modelo avanzado con asignación de polos y optimización del ITAE.
  5. *Comparar* el PID con un LQR y un LQI mediante ITAE, IAE, ISE, sobrepaso, tiempos, MSE, VRMS y tasa de éxito en Monte Carlo.
  6. *Evaluar* la robustez de cada controlador ante sesgo de la IMU, límite de corriente, retardo e incertidumbre de parámetros.

---

## 6. Secuencia de trabajo

### Fase 0. Preparar el terreno

**Alcance de las marcas del 20-dic-2026.** Las casillas técnicas de las fases 0 y 1 registran la ejecución local en el equipo de César. La rama `a2/limpieza` se integró localmente en `avance2` en el commit `c3a467e`. El Anexo A documenta la corrección del margen inferior del PID. La rama `a2/actuador` parte de ese commit. La integración local no acredita la revisión en los demás equipos. Se compiló el informe con XeLaTeX y se confirmó la licencia de System Identification Toolbox en este equipo. Los comandos vigentes están en el README.

**0.1 Rama de trabajo** · C · requiere: nada
- [x] Crear `avance2` desde `main` actualizado.
- [ ] Acordar el flujo: una rama por bloque de trabajo (`a2/limpieza`, `a2/actuador`, `a2/sysid`, `a2/control`, `a2/simulacion`, `a2/informe`), un PR hacia `avance2` y la revisión de otro integrante con la lista de 10.1.
- IT: la rama existe en GitHub y los tres la tienen clonada; ninguna rama se llama `claude/*`.

**0.2 Entorno de Python** · todos · requiere: nada
- [x] `pip install pytest` y crear `python/requirements.txt` con numpy, scipy, matplotlib y pytest [H11].
- [x] Correr el programa y los tests (comandos en la sección 12).
- IT: 9 de 9 tests en verde en los tres equipos; los CSV regenerados no cambian.

**0.3 Entorno de MATLAB** · todos · requiere: nada
- [x] Correr `Cubo.validar()` y `runtests('test_cubo')`.
- [x] Con `ver`, confirmar Control System Toolbox, Simulink Control Design y **System Identification Toolbox**. Si falta la última, se usa el plan B de 4.8.
- IT: 10 de 10 tests en verde; se sabe qué integrante tiene qué licencias.

**0.4 Compilación del informe** · C · requiere: nada
- IT: el `main.pdf` actual se regenera con XeLaTeX sin errores.

**0.5 Script de revisión** · C · requiere: nada
- [x] Correr el script `revision_final.py` de la skill de código limpio sobre el repo (comando en la sección 12).
- IT: la lista de hallazgos coincide con la tabla 4.15 (es la línea base).

**0.6 Este plan fuera del repo** · C · requiere: nada
- [x] Mover este archivo fuera de la carpeta del repo o agregarlo a `.git/info/exclude`, para que nunca entre a un commit [H4].
- IT: `git status` no lo muestra.

**0.7 Feedback del Avance 1** · C · requiere: nada
- [ ] Revisar la hoja "Avance 1 - Proyecto" de la planilla de notas.
- [ ] Si no está publicada, escribir al profesor de laboratorio (Aaron Aguilar) para pedirla y, de paso, **confirmar que el reenfoque a cubo de reacción está aprobado** (pregunta abierta en `docs/PLAN.md`). El correo se manda solo con el visto bueno de César.
- IT: feedback recibido, o el correo enviado y anotado en la sección 11.

**0.8 Tabla de trazabilidad** · C · requiere: 0.7
- [ ] Empezar el Anexo A con una fila por observación (del A1 y del feedback conocido de 3.2): observación, cambio realizado, dónde se ve.
- IT: ninguna observación sin fila; al cierre, ninguna "pendiente".

**0.9 Reunión de arranque** · todos · requiere: 0.2 a 0.5
- [ ] Confirmar responsables, leer juntos la sección 4 y tomar las decisiones de la sección 11.
- [ ] Confirmar la hora límite y el medio de entrega.
- IT: las decisiones quedan anotadas en la sección 11.

**Puerta 0:** entorno en verde en los tres equipos, decisiones tomadas y reglas de la sección 4 leídas por todos.

### Fase 1. Limpiar el código del A1 antes de agregar nada

Método de refactorización de la skill: primero las pruebas, después cambios pequeños con todo en verde y un commit por cambio. **Los resultados numéricos no pueden cambiar en esta fase.**

**1.1 Línea base de resultados** · C · requiere: puerta 0
- [x] Guardar una copia de `resultados/*.csv` fuera del repo y anotar la lista de tests actual, para compararlos al final de la fase.
- IT: copia guardada.

**1.2 Comentarios de los tests** · S · requiere: 1.1 · `[H2][T10]`
- [x] Un comentario al inicio de cada uno de los 9 tests de Python: qué evalúa y qué fallo atraparía.
- [x] Completar el porqué en los 10 tests de MATLAB.
- [x] Comentar `jacobiano_analitico` como auxiliar de los tests (qué representa y para qué la usan).
- IT: el script de revisión no reporta tests sin comentario; otro integrante confirma que cada comentario es cierto [H3].

**1.3 Comentarios de intención faltantes** · C · requiere: 1.1 · `[H1][H3]`
- [x] Comentar los 8 métodos de la tabla 4.15.
- [x] Docstring de módulo de `cubo.py` en 1 a 3 líneas; el uso pasa al README.
- IT: el script no reporta funciones sin comentario; cada comentario dice para qué existe la función, no qué hace línea a línea.

**1.4 Una sola fuente para los números de diseño** · S · requiere: 1.1 · `[G5][G25][G22]`
- [x] Constantes con nombre para las ganancias del PID, los máximos de Bryson del LQR, la dispersión del Monte Carlo, el golpe de prueba y el ruido del sensor, cada una con su criterio en el comentario.
- [x] Lo mismo en MATLAB, y que la prueba de validación compare las de ambos lenguajes.
- IT: ninguna ganancia ni peso aparece escrito como número suelto más de una vez por lenguaje.

**1.5 Legibilidad local** · D · requiere: 1.1 · `[G19][G12][N1][G25]`
- [x] Variables explicativas en la línea de `ts` de `metricas()`.
- [x] RK4 con una etapa por línea.
- [x] `fila()` pasa a `fila_csv()`; el `1e-12` de `routh()` pasa a una constante con su razón.
- IT: el revisor entiende cada línea sin preguntar.

**1.6 Separar responsabilidades de `entrega1()` y `entrega2()`** · C · requiere: 1.4 · `[G30][F1]`
- [x] Separar simulación, cálculo de métricas, gráficos y escritura de CSV.
- [x] Introducir un objeto `Escenario` (condición inicial, duración, golpe, sesgo, ruido) en vez de los argumentos sueltos de `simular()`.
- IT: ninguna función hace más de una cosa; ninguna recibe más de tres argumentos sin un objeto que los agrupe.

**1.7 Dividir los archivos por responsabilidad** · C (Python) y D (MATLAB) · requiere: 1.2 a 1.6 · `[H7]`
- [x] Python y MATLAB según 4.8, sin archivos diminutos y sin duplicar nada entre archivos.
- [x] Actualizar los imports de los tests y las rutas que usa MATLAB para leer los CSV de Python.
- IT: ningún archivo pasa de unas 400 líneas; los tests pasan; `validar()` pasa.

**1.8 Documentos del repo** · C · requiere: decisión 9 · `[H4][H3][H9]`
- [x] Sustituir `docs/PLAN.md` por `docs/modelo.md` con las ecuaciones y el argumento de control. Actualizar el enlace en el README.
- [x] README: el propósito de tener Python y MATLAB (4.12), los comandos actualizados y qué está probado (solo simulación).
- IT: el script no reporta símbolos prohibidos en documentos; ningún documento afirma algo que el código no hace.

**1.9 Comprobación de la fase** · C · requiere: 1.1 a 1.8
- [x] Regenerar los resultados y compararlos con la copia de 1.1.
- [x] Comparar la lista de tests con la de 1.1: ninguno desaparece.
- [x] Correr el script de revisión.
- La versión original y la reorganizada produjeron los mismos ocho CSV en este equipo antes de corregir el margen de ganancia. El cálculo original dio `-Inf` al regenerarlo y el CSV del repositorio decía +2,69 dB. Para el PID del A1, el cruce por el origen ocurre al reducir la ganancia a 0,30776 veces la nominal. Se conserva el modo libre en el análisis de estados y se cancela el factor común solo en la transferencia para calcular los márgenes.
- IT: CSV idénticos (o diferencias de punto flotante explicadas); los mismos tests o más; el script sin hallazgos reales.

**Puerta 1:** código del A1 limpio, en verde, con los mismos resultados y fusionado a `avance2`. Desde aquí, todo código nuevo nace cumpliendo la sección 4.

### Fase 2. Modelo no lineal avanzado (el actuador y los sensores reales)

**2.1 Driver y límite de corriente** (ruta crítica) · C · requiere: puerta 1, decisiones 1 y 2 · `[H1][H3][G25]`
- [x] Elegir el maxon ESCON 50/5 y documentar su ficha en `docs/fuentes.md`. Entrega 5 A continuos y admite 15 A de pico durante menos de 20 s. Con 24 V de alimentación, el límite de salida es 23,52 V.
- [x] Modelo recomendado: limitar el voltaje para que la corriente no pase de $I_{max}$, como un driver en modo voltaje con límite de corriente: $u_{eff} = \mathrm{clip}(u,\; -R I_{max} + K_e\omega_w,\; R I_{max} + K_e\omega_w)$ y luego $\mathrm{clip}(\cdot, \pm V_{max})$. Justificar la elección en el comentario de la función.
- [x] Implementarlo en Python y MATLAB con `I_max_A` en los parámetros y su fuente en el comentario.
- [x] Calcular el ángulo máximo recuperable estático $\theta_{max} = \arcsin(K_t I_{max} / m g d)$: unos 34° con 15 A y unos 11° con 5 A.
- [x] Agregar la corriente RMS como chequeo térmico frente a los 2,36 A continuos del motor.
- IT: `i_max_A` no supera $I_{max}$ en ninguna corrida; $\theta_{max}$ queda en la tabla de parámetros.

**2.2 Velocidad máxima de la rueda** · C · requiere: 2.1
- [x] Documentar que la saturación por fuerza contraelectromotriz sale del modelo: $\omega_{max} \approx V_{max}/K_e = 716$ rad/s (unas 6840 rpm, frente a 6700 rpm del catálogo, por la fricción).
- [x] Comprobarlo con una simulación a 24 V constantes con el cubo fijo.
- IT: el número del modelo y el del catálogo difieren menos de un 3 %.
- **Estado:** 6689,59 rpm a 24 V frente a 6700 del catálogo (−0,16 %); 6556,73 rpm a 23,52 V.

**2.3 Modelo de sensores** · S · requiere: puerta 1 · `[H4][H1]`
- [x] IMU: ángulo con sesgo y ruido; giroscopio con su propio sesgo y ruido, con valores de la hoja de datos de un MEMS citada.
- [x] Velocidad de la rueda: cuantización de los sensores Hall o del encoder en un período de 2 ms.
- [x] Corriente: ruido y cuantización del ADC del driver.
- [x] Solo se implementa lo que algún escenario de la fase 6 usa; lo demás va como supuesto [H4].
- IT: tabla sensor, variable, modelo de error, valores y fuente; los escenarios E1 y E3 corren con los sensores nuevos.

**2.4 Retardo de cómputo y PWM** · S · requiere: 2.3 · `[H4]`
- [x] Un período de retardo entre la medición y el voltaje, usado en el escenario E8.
- [ ] Resolución del PWM y zona muerta del driver solo si algún escenario las usa; si no, quedan como supuestos.
- IT: cada parámetro nuevo se usa en al menos un escenario y tiene fuente o justificación.
- **Estado:** Retardo de 1 y 2 períodos usado en E8. **Falta:** anotar en `docs/modelo.md` que el PWM y la zona muerta quedan como supuestos.

**2.5 Sensibilidad a la regularización de Coulomb** · D · requiere: puerta 1
- [x] Simular E1 y E3 con `W_SUAVE` de 0,01, 0,1 y 1 rad/s y reportar el cambio en el ITAE y en la velocidad final de la rueda.
- IT: el cambio es menor al 5 % y se dice, o se justifica el valor elegido.
- **Estado:** ITAE cambia hasta 3,78 %; la velocidad final supera el 5 % (4,16 rpm) y se justifica 0,1 rad/s en `docs/modelo.md`.

**2.6 Fricción del pivote** · D · requiere: nada
- [x] Estimar su efecto a mano y dejarlo como supuesto en el informe, **sin código** (ningún escenario lo usa) [H4].
- IT: una fila en la tabla de supuestos con el orden de magnitud.

**2.7 Mapa de no linealidades** · C · requiere: 2.1 a 2.4
- [x] Tabla: no linealidad, ecuación, parámetro y fuente, dónde está implementada (Python, MATLAB o Simulink), efecto esperado y escenario que la prueba.
- IT: cada fila tiene un escenario de la fase 6.

**2.8 Simulink del Avance 2** · C · requiere: 2.1 a 2.4 · `[H1][H7]`
- [x] Extender la construcción por código con los subsistemas `Driver`, `Sensores` y `Retardo`, y un subsistema de controlador con selector (PID, PID con lazo de rueda, LQR, LQI).
- [x] Cada subsistema lleva una anotación en español que diga para qué existe (el equivalente de H1 en Simulink).
- [x] Regenerar `cubo.slx` **solo por código**; nunca se edita a mano.
- [x] Exportar las capturas para el informe.
- IT: `validar()` pasa con los casos nuevos (error Simulink frente a Python menor a 1e-6); las capturas están en `informe/figuras/`.
- **Estado:** `validar()` mide el error en los primeros 10 s (ver README): en E3 con LQI el redondeo crece por el polo inestable en reposo. Las capturas del A2 (cubo, planta, driver, sensores, retardo y cada controlador) se exportan a `resultados/figuras/`; **falta** llevarlas al informe (ver 6.6).

**2.9 Pruebas del modelo avanzado** · S · requiere: 2.1 a 2.4 · `[H2][T5]`
- [x] Python y MATLAB: límite de corriente, velocidad máxima de la rueda, sesgo del giroscopio, estabilidad con un período de retardo, equilibrio con la rueda girando (3.2) y Coulomb cerca de $\omega=0$.
- [x] Cada test con su comentario de qué evalúa y por qué (4.3).
- IT: todos en verde; el script no reporta tests sin comentario.

**Puerta 2:** el modelo avanzado corre igual en Python, MATLAB y Simulink; ninguna corriente pasa de $I_{max}$; pruebas en verde; el script de revisión sin hallazgos reales en lo nuevo.

### Fase 3. Linealización avanzada (puede ir en paralelo con las fases 4 y 5)

**3.1 Model Linearizer** · D · requiere: 2.8
- [ ] Linealizar en $x=0$ con **Model Linearizer** (la herramienta que nombra el enunciado), guardar la captura y comparar con el Jacobiano analítico y con `linearize`.
- IT: captura guardada y una fila nueva en la tabla de validación.
- **Estado:** **Pendiente, paso manual:** en MATLAB, `mdl=Linealizacion.modeloPlanta(); open_system(mdl)`, abrir Model Linearizer, generar el Bode, exportar `linsys1`, guardar la captura y correr `Linealizacion.compararApp(linsys1); close_system(mdl,0)`.

**3.2 Familia de equilibrios con la rueda girando** · D · requiere: puerta 2
- [x] Equilibrios: $\theta=0$, $\dot\theta=0$, $\omega_w=\omega_0$, $i_0=\tau_f(\omega_0)/K_t$, $u_0=R i_0+K_e\omega_0$.
- [x] Linealizar en $\omega_0$ de 0, 100, 500, 1000, 3000 y 6000 rpm. La pendiente de Coulomb en $\omega=0$ es $\tau_c/0{,}1 = 2{,}46\times10^{-2}$ N m s/rad, unas 2300 veces $b_w$: hay que mostrar ese efecto.
- [x] Graficar los polos en función de $\omega_0$ y repetir dos puntos con `findop` en Simulink.
- IT: figura y tabla de polos; analítico frente a Simulink con diferencia menor a 1e-6.
- **Estado:** Diferencia máxima 6,67e-9 s⁻¹ (`resultados/lin_equilibrios.csv`, `lin_polos.png`).

**3.3 Rango de validez del modelo lineal** · D · requiere: 2.1
- [x] Lazo abierto y lazo cerrado con PID para $\theta_0$ de 1° a 30°, con y sin límite de corriente; error RMS entre el modelo lineal y el no lineal.
- [x] Ángulo a partir del cual el error relativo supera el 10 %.
- IT: figura de error frente a $\theta_0$ y una frase con número para la Discusión.
- **Estado:** Lazo abierto: error máximo 1,19 %. Con PID supera el 10 % ya a 1° (`docs/linealizacion.md`).

**3.4 Clasificación de la estabilidad** · D · requiere: 3.2
- [x] Hartman-Grobman (clase 5): dónde se puede concluir del modelo lineal al no lineal y dónde no (el polo en $s=0$ del PID no es hiperbólico).
- [x] Clasificar cada lazo cerrado como asintóticamente estable, marginalmente estable o inestable.
- IT: columna de clasificación en la tabla de márgenes (5.10).

### Fase 4. Identificación de sistemas (*data-driven*, puede ir en paralelo con las fases 3 y 5)

**4.1 Diseño del experimento** · D · requiere: puerta 2, 0.3
- [x] Subsistema motor-rueda con el cubo bloqueado; entrada $u$, salida $\omega_w$ medida con la cuantización y el ruido de 2.3.
- [x] PRBS o multiseno con amplitud y ancho de banda justificados, sin saturar la corriente; una variante **con offset** (la rueda no cruza cero) y otra **sin offset** (cruces por cero, donde manda Coulomb).
- [x] $T_s$ de 2 ms, duración de 60 a 120 s, semilla fija.
- IT: tabla del dataset con N, $T_s$, amplitud, ancho de banda, SNR y partición de estimación y validación.

**4.2 Generar los datos** · D · requiere: 4.1 · `[H1][E1]`
- [x] Simular en Simulink y guardar en `datos/` con una función que los regenere.
- IT: los archivos se regeneran idénticos con la misma semilla.

**4.3 Preprocesamiento** · D · requiere: 4.2 · `[H5]`
- [x] `iddata`, quitar media o tendencia y filtrar si corresponde, con el porqué de cada paso.
- [x] La lectura del dataset es un borde: ahí se valida el formato, y en ninguna otra parte [H5].
- IT: figura de entrada y salida y un párrafo de preprocesamiento.

**4.4 Caja negra lineal** · D · requiere: 4.3
- [x] ARX con barrido de órdenes, ARMAX, OE y `tfest`.
- [x] Criterios: ajuste NRMSE en **validación**, FPE, AIC y análisis de residuos.
- [x] Comparar el Bode identificado con el del modelo físico.
- IT: tabla de estructuras; la mejor lineal con ajuste de 90 % o más en el dataset sin cruces; residuos dentro de las bandas.
- **Estado:** ARMAX 99,42 % y OE 99,42 % sin retardos fuera de banda; se prefiere OE.

**4.5 Caja negra no lineal** · D · requiere: 4.4
- [x] NARX o Hammerstein-Wiener sobre el dataset con cruces por cero; mostrar que el ARX pierde ajuste cerca de $\omega_w=0$ y que el NARX lo recupera.
- IT: ajuste NARX de 95 % o más y mejor que el ARX con cruces.
- **Estado:** NARX 96,95 % frente a 83,0 % del mejor ARX con cruces.

**4.6 Caja gris** · D · requiere: 4.3
- [x] Estimar $K_t$, $R$, $I_w$, $b_w$ y $\tau_c$ desde los datos, partiendo de valores perturbados un 30 %.
- IT: tabla parámetro, catálogo, estimado, error % e IC 95 %; errores menores al 5 % en $K_t$, $R$ e $I_w$.
- **Estado:** K_t 0,44 %, R 0,22 %, I_w 0,66 %, τ_c 0,66 %. b_w queda mal condicionado (47 %) y se conserva el nominal. No se usó el plan B (4.8).

**4.7 Uso del modelo identificado** · D · requiere: 4.4 a 4.6 · `[H9]`
- [x] Usarlo para algo concreto: validar el subsistema físico, diseñar el lazo de rueda de 5.3, o ambos.
- [x] Decir con honestidad que los datos son simulados: se prueba el método; con el prototipo, los mismos scripts reciben datos de banco.
- IT: un párrafo que diga para qué sirvió y cuál es su límite.

**4.8 Plan B sin System Identification Toolbox** · D · solo si 0.3 falla
- [ ] ARX por mínimos cuadrados con numpy y caja gris con `scipy.optimize.least_squares`, con las mismas tablas e indicadores.

### Fase 5. Diseño de control (puede ir en paralelo con las fases 3 y 4)

**5.1 PID con el modelo avanzado** · S · requiere: 2.1 · `[H1][G25]`
- [x] Verificar el diseño del A1 con el límite de corriente; si satura todo el tiempo, bajar $\omega_n$ con un criterio (pico de corriente ante el golpe de prueba menor o igual a $I_{max}$).
- [x] Explicar por qué no Ziegler-Nichols: la planta es inestable en lazo abierto, así que no hay curva de reacción y el procedimiento estándar de la ganancia crítica no aplica.
- [x] Justificar la derivada del giroscopio, la discretización y el antienrollamiento; el criterio de cada ganancia queda en el comentario de su constante.
- IT: tabla de ganancias con criterio, polos y pico de corriente.
- **Estado:** Se mantiene la sintonía por polos: pico 15 A, menos del 1 % del tiempo en el límite.

**5.2 Defecto estructural del PID** · S · requiere: nada
- [x] Recuperar del A1 el polo en $s=0$, la rueda sin regular y la caída con sesgo de 1° a los 4,47 s.
- IT: un párrafo con la figura de sesgo.

**5.3 PID con lazo externo de velocidad de rueda** · S · requiere: 5.1
- [x] Lazo externo PI o P sobre $\omega_w$ que corrige la referencia de $\theta$, al menos 5 a 10 veces más lento que el lazo interno.
- [x] Probarlo con sesgo de 1°.
- IT: con sesgo de 1° la rueda no llega a su velocidad máxima y el cubo no cae; si no funciona, se documenta como resultado negativo.

**5.4 Optimización computacional del PID** · S · requiere: 5.1 · `[F1]`
- [x] `fminsearch` sobre Kp, Ki y Kd minimizando el ITAE más una penalización del VRMS, en el modelo **no lineal**, con E1 y E2 y restricción de corriente.
- IT: tabla asignación de polos frente a optimizado; cualquiera de los dos resultados sirve si está explicado.
- **Estado:** `fminsearch` agotó las 100 evaluaciones; baja el ITAE pero pasa 3 a 4 % del tiempo en el límite de corriente. Explicado en `docs/control.md`.

**5.5 LQR (bonificación)** · S · requiere: 2.1
- [x] Re-sintonizar con Bryson usando $I_{max}$ del driver (hoy usa 10 A).
- [x] Márgenes en la entrada y coincidencia Python con MATLAB (`dlqr`).
- IT: K en la tabla de ganancias; márgenes en la tabla; diferencia menor a 1e-9.

**5.6 LQI sobre la velocidad de la rueda (bonificación, núcleo)** · S · requiere: 5.5 · `[H1]`
- [x] Estado aumentado con la **integral de la velocidad de la rueda, no de $\theta$**: integrar el $\theta$ medido con sesgo empujaría el $\theta$ real a $-b$, que no es un equilibrio. Este porqué va en el comentario de la clase.
- [x] Pesos de Bryson también para la integral, justificados.
- [x] Probar con sesgo de 1°: hoy el LQR termina con la rueda en unos −2900 rpm y unos 10 V permanentes.
- IT: con sesgo de 1°, la rueda final bajo 100 rpm y el voltaje final bajo 1 V; tasa de éxito del Monte Carlo de 99 % o más.
- **Estado:** E3 con LQI: −3,0 rpm y −0,66 V. Monte Carlo 100 % con N = 200 (falta subir N, ver 6.3).

**5.7 Estimador de sesgo** (opcional) · S · requiere: 5.5
- [ ] Filtro de Kalman discreto con el sesgo como estado.
- IT: el sesgo estimado converge con error menor a 0,05° en menos de 5 s.

**5.8 MPC** (opcional, solo si 5.1 a 5.6 están cerradas) · S · requiere: 5.5
- [ ] MPC con restricciones de $u$ e $i$, horizonte y pesos justificados.
- IT: corre en Simulink y entra en la tabla maestra.

**5.9 Controladores en Simulink** · C · requiere: 2.8, 5.1 a 5.6
- [x] Cada controlador en su subsistema del selector, con su anotación.
- IT: `validar()` pasa para PID, LQR y LQI en E1 y E3.

**5.10 Tabla de márgenes y robustez** · D · requiere: 5.1 a 5.6, 3.2
- [x] Para cada controlador: polos, clasificación, MG, MF, margen de retardo y $M_s$, en $\omega_0=0$ y en otro punto de la familia.
- IT: tabla sin celdas vacías.

**5.11 Pruebas de los controladores** · S · requiere: 5.1 a 5.6 · `[H2]`
- [x] Python y MATLAB: el PID asigna los polos pedidos con el modelo nuevo, el LQR y el LQI estabilizan el modelo lineal, el LQI lleva la rueda a cero con sesgo.
- IT: todos en verde y con su comentario.

**Puerta 3** (fases 3, 4 y 5 cerradas): linealización, identificación y controladores con sus tablas, en Simulink y con pruebas en verde.

### Fase 6. Simulación y validación

**6.1 Matriz de escenarios** · S · requiere: puerta 3 · `[F1][H4]`

| ID | Escenario | Qué prueba | Duración simulada |
|---|---|---|---|
| E1 | Regulación desde $\theta_0=5^\circ$ | Respuesta transitoria | 3 s |
| E2 | E1 más un golpe de 0,5 N m durante 20 ms en $t=1{,}5$ s | Rechazo de perturbación | 3 s |
| E3 | Sesgo de 1° en la IMU desde $\theta_0=0$ | Defecto estructural del PID, LQI | 20 s |
| E4 | Ruido de sensores realista | Sensibilidad al ruido, VRMS | 5 s |
| E5 | Límite de corriente continuo y de pico | Saturación del actuador | 3 s |
| E6 | Barrido de $\theta_0$ de 1° a 40° | Región de atracción | 3 s |
| E7 | Golpe creciente hasta la caída | Perturbación máxima rechazable | 3 s |
| E8 | Retardo de 1 y 2 períodos | Robustez temporal | 3 s |
| E9 | Monte Carlo (6.3) | Robustez paramétrica, tasa de éxito | 5 s |

- [ ] Cada escenario es un objeto `Escenario` definido una sola vez por lenguaje y se corre con una función.
- IT: los 9 corren en Python y MATLAB; cada parámetro del modelo avanzado se usa en al menos uno.
- **Estado:** Hechos E1, E2, E3, E8 (1 y 2 períodos) y E9 en Python, con los cuatro controladores. **Faltan E4, E5, E6 y E7.**

**6.2 Métricas y criterio de éxito** · S · requiere: 6.1
- [ ] Mantener tr, ts (banda de ±0,5°), Mp, IAE, ISE, ITAE, MSE en régimen, VRMS, ω máx e i máx; agregar la corriente RMS, la energía y la velocidad final de la rueda.
- [ ] Cada métrica con su ecuación en el informe y el **criterio de éxito** explícito (agregar $|\omega_w| < \omega_{max}$ al final).
- IT: las ecuaciones del informe coinciden con el código en ambos lenguajes [H3].
- **Estado:** Ya están la corriente RMS y la velocidad y tensión finales. **Falta** la energía y escribir el criterio de éxito en el informe.

**6.3 Monte Carlo en MATLAB** · S · requiere: 6.2
- [ ] Las mismas distribuciones que en Python más las nuevas ($I_{max}$ ±10 %, sesgo del giroscopio), definidas en una sola tabla con su fuente.
- [ ] **Las mismas muestras para todos los controladores** (comparación pareada), exportadas de Python o con la misma semilla.
- [ ] Justificar N con el intervalo de Wilson al 95 %: N=500 da unos ±4,4 puntos en el peor caso (p = 50 %) y bastante menos cerca del 100 %; N=1000 da unos ±3,1.
- IT: N de 500 o más por controlador, con IC y medianas; Python y MATLAB coinciden en la tasa de éxito.
- **Estado:** Hoy el Monte Carlo corre solo en Python con N = 200: PID 80,5 %, LQR, Rueda y LQI 100 %. LQI supera la corriente nominal en 39 corridas y LQR en 5.

**6.4 Error de Monte Carlo y estadística** · S · requiere: 6.3
- [ ] Envolvente de $\theta(t)$ con percentiles 5, 50 y 95 por controlador (la figura de "error de Monte Carlo" de la rúbrica).
- [ ] Diagramas de caja del ITAE, del VRMS y de la corriente RMS.
- IT: dos figuras y la tabla de Monte Carlo con IC.

**6.5 Validación cruzada extendida** · C · requiere: 2.8, 5.9
- [x] Agregar los casos con límite de corriente, LQI, retardo y sensores nuevos.
- IT: error máximo menor a 1e-6 en los casos deterministas.
- **Estado:** Casos con LQI, retardo y sensores agregados en `matlab/Validacion.m`; el error se mide en los primeros 10 s.

**6.6 Figuras finales** · C · requiere: 6.1 a 6.5 · `[H1]`
- [ ] Estilo uniforme: misma paleta por controlador, unidades en todos los ejes, texto en español.
- [ ] Unas 13 a 15 figuras, algunas como subfiguras; cada una se regenera con un comando.
- IT: cada figura se cita en el texto y tiene su fuente.
- **Estado:** **Ojo:** `python/figuras.py` ahora guarda en `resultados/figuras/`, pero el informe lee `informe/figuras/`. Decidir una sola carpeta.

**6.7 Números del informe generados desde los CSV** · C · requiere: 6.2 · `[H3]`
- [ ] Script que escriba `informe/valores.tex` con una macro por número clave; en el texto se usan las macros.
- IT: cambiar un parámetro y recompilar actualiza el texto; ningún resultado está escrito a mano en las secciones 6 y 7.

**Puerta 4 (congelamiento técnico):** los CSV y las figuras finales están en `avance2`. Desde aquí no se cambian el modelo ni los controladores; solo se corrigen errores.

### Fase 7. Redacción del informe

**7.1 Esqueleto con las 8 secciones** · C · requiere: puerta 0 (puede empezar en paralelo con la fase 1)
- [ ] Nuevo orden de secciones en `main.tex`, dividido con `\input{secciones/...}` para evitar conflictos de merge; mover el texto del A1 a donde corresponda.
- [ ] Portada del Avance N°2.
- [ ] Sin marcas `TODO` en el `.tex`: lo pendiente se sigue en este plan [H4].
- IT: compila con las 8 secciones y los anexos.

**7.2 Introducción** · C · requiere: 7.1
- IT: una página como máximo, termina en la transición a lo avanzado y en la hoja de ruta.

**7.3 Identificación de la problemática** · C · requiere: 7.1, puerta 2
- IT: tabla problema, efecto, solución y sección; cada problema con un número del proyecto.

**7.4 Objetivos** · todos · requiere: 0.9
- IT: los tres aprueban la redacción; un verbo por objetivo; cada específico tiene su conclusión en 7.9.

**7.5 Modelación avanzada, parámetros y supuestos** · C y D · requiere: fases 2, 3 y 4
- IT: flujo de variables explícito entre subsistemas; una fuente por parámetro; los supuestos dicen qué limitaciones siguen vigentes.

**7.6 Diagrama de subsistemas del A2** · C · requiere: 2.1 a 2.3
- IT: seis bloques (controlador, driver, motor, rueda, estructura, sensores) con todas las variables.

**7.7 Diseño de control** · S · requiere: fase 5
- IT: cada ganancia con su criterio; al menos una captura de Simulink del controlador; tabla de márgenes completa.

**7.8 Simulación y Discusión** · S (§6) y C (§7) · requiere: puerta 4
- [ ] §6 describe los resultados sin repetir las tablas.
- [ ] §7 responde: cuánto cambia el modelo avanzado frente al lineal; qué no linealidad afecta más al PID; qué ganan el LQR y el LQI y a qué costo; qué errores son numéricos, de modelo o de generalización.
- IT: cada afirmación de §7 tiene un número y una figura o tabla que la respalda.

**7.9 Conclusiones y trabajo futuro** · C · requiere: 7.8
- [ ] Una conclusión por objetivo específico, en el mismo orden.
- [ ] Trabajo futuro: SIL (código generado del controlador contra la planta simulada), PIL, HIL, banco de identificación con el prototipo, linealización por realimentación (Bobrow 2020, Muehlebach 2017), equilibrio en 3D.
- IT: ningún objetivo sin conclusión ni conclusión sin objetivo.

**7.10 Referencias** · D · requiere: nada (puede ir desde la fase 0)
- [ ] Verificar el DOI o ISBN de cada una antes de agregarla; formato IEEE.
- [ ] Candidatas (pendientes de verificar): Ljung, *System Identification*, 1999; Åström y Hägglund, *Advanced PID Control*, 2006; Åström y Murray, *Feedback Systems*; Olsson, Åström, Canudas de Wit, Gäfvert y Lischinsky, "Friction models and friction compensation", *European Journal of Control*, 1998; Bryson y Ho, *Applied Optimal Control*, 1975; Khalil, *Nonlinear Systems*, 2002; Franklin, Powell y Emami-Naeini, *Feedback Control of Dynamic Systems*; Simon, *Optimal State Estimation*, 2006 (si se hace 5.7); las candidatas de `docs/fuentes.md`. Las hojas de datos del driver y de la IMU se citan, pero no cuentan para el mínimo.
- IT: 12 o más referencias **científicas** verificadas y citadas en el texto.

**7.11 Anexos** · C · requiere: 0.8, 9.3
- IT: Anexo A y Anexo B completos.

### Fase 8. Calidad del informe

**8.1 Extensión** · C · requiere: fase 7
- IT: 12 a 15 páginas de cuerpo.

**8.2 Coherencia de números y parámetros** · D · requiere: 6.7
- IT: la misma planta y los mismos parámetros en todo el informe; los números del texto vienen de `valores.tex`.

**8.3 Frases duplicadas y redacción** · S · requiere: fase 7
- IT: cero duplicados; títulos temáticos, ninguno copiado del enunciado.

**8.4 Compilación limpia** · C · requiere: fase 7
- IT: sin `??` ni referencias indefinidas; todas las figuras y tablas citadas en el texto.

**8.5 Lectura cruzada** · todos · requiere: 8.1 a 8.4
- [ ] Cada integrante lee las secciones que no escribió con la rúbrica al lado.
- IT: todos los comentarios resueltos, o descartados con una razón.

**8.6 Autoevaluación con la rúbrica** · C · requiere: 8.5
- IT: 6,5 o más en cada criterio de 3.2, o una acción concreta para subirlo.

### Fase 9. Revisión final del código y reproducibilidad (sección R de la skill)

**9.1 Revisión de cada PR hacia `avance2`** (se aplica durante todas las fases) · revisor distinto del autor
- [ ] El autor leyó entero cada archivo que sube, incluido lo generado con IA, y lo ejecutó [H12].
- [ ] El revisor pasa la lista de 10.1 y cita los códigos (`[H1]`, `[G25]`) en sus comentarios.
- [ ] Cada comentario del revisor queda resuelto (aplicado, o descartado con una razón) antes de fusionar.
- IT: ningún hilo sin respuesta al fusionar.

**9.2 Revisión final antes del último push** · C · requiere: puerta 4
- [ ] Correr el script de revisión y decidir cuáles de los candidatos son faltas reales.
- [ ] Leer completo cada archivo del programa, de los tests y de la documentación, buscando lo que el script no ve: comentarios que narran, comentarios falsos, código muerto, validación interna, parámetros sin uso, estilo desparejo. El script no revisa los comentarios de las funciones de MATLAB: esos se revisan a mano.
- [ ] Verificar cada comentario nuevo contra el código [H3].
- [ ] Ejecutar todo: tests de Python y MATLAB, `python -m pyflakes`, `checkcode` de MATLAB, `validar()` y el programa completo.
- [ ] Medir el diff de `main...avance2` separado en programa, tests, documentación e informe.
- IT: cero hallazgos reales del script; todo en verde; las cifras del diff anotadas en la descripción del PR final.

**9.3 Script único de reproducción** · C · requiere: puerta 4 · `[E1][E2]`
- [ ] Un `reproducir.ps1` que corra Python, los tests, MATLAB, la validación, la identificación y compile el informe, en ese orden, con su comentario de encabezado.
- IT: desde un clon limpio, un integrante distinto del autor lo reproduce todo sin ayuda.

**9.4 Encabezados y comentarios** · todos · requiere: puerta 4 · `[H1][H3]`
- [ ] Cada archivo con su encabezado actualizado (qué hace y por qué existe) y comentarios del porqué (el feedback del Quiz 2).
- [ ] Revisar que cada valor que el informe dice que se usa, se use de verdad en el código (el feedback del Quiz 1).
- IT: ningún encabezado del A1 desactualizado.

**9.5 README y fuentes** · C · requiere: 9.3
- IT: el README explica el A2, la identificación, cómo reproducir y qué está probado; `docs/fuentes.md` incluye el driver, la IMU y las referencias nuevas.

**Puerta 5:** revisión final aprobada, reproducción comprobada por otro integrante e informe autoevaluado.

### Fase 10. Entrega y cierre

**10.1 Cierre del repositorio** · C · requiere: puerta 5
- [ ] PR de `avance2` a `main` (uso interno: basta con que se entienda qué entra).
- [ ] Merge, tag `avance2` y PDF final en `informe/`. El push y el merge, con el visto bueno de César.
- IT: el tag existe y el PDF del tag es el que se entrega.

**10.2 Entrega del PDF** · C · requiere: 10.1
- [ ] Nombre de archivo según lo que pida el curso, portada con los tres integrantes y enlace al repositorio.
- [ ] Entregar con margen respecto de la hora límite.
- IT: comprobante de entrega guardado.

**10.3 Puente a la entrega final** · C · requiere: 10.2
- [ ] Anotar, fuera del repo, lo que queda para la entrega final: informe refinado, defensa de 20 a 25 minutos con PPT USACH, `.m` y `.slx` reproducibles.
- IT: lista de pendientes escrita.

---

## 7. Orden y dependencias

Las fases son secuenciales salvo donde se indica. Lo que cada uno puede hacer en paralelo:

- **Antes de la puerta 1:** C hace 0.6 a 0.8, 1.3, 1.6, 1.8 y empieza 7.1; D hace 1.5 y 7.10; S hace 1.2 y 1.4. La división de archivos (1.7) va al final de la fase, cuando lo demás está fusionado, porque toca todo.
- **Fase 2:** C hace el actuador (2.1, 2.2, 2.7, 2.8); S hace los sensores, el retardo y las pruebas (2.3, 2.4, 2.9); D hace 2.5 y 2.6.
- **Fases 3, 4 y 5 en paralelo:** D lleva linealización e identificación; S lleva los controladores; C integra todo en Simulink (2.8, 5.9) y prepara 6.7.
- **Fase 6:** S lleva escenarios, métricas y Monte Carlo; C lleva la validación cruzada y las figuras; D cierra 5.10 y 3.4.
- **Fase 7:** cada uno escribe la sección de lo que hizo; C integra.
- **Fases 8 a 10:** todos leen; C cierra.

Reglas de la secuencia:
- No se cruza una puerta sin cumplirla. Si una tarea de la ruta crítica se traba, se aplica el orden de recorte de la sección 9.
- Después de la puerta 4 no se cambian el modelo ni los controladores.
- Al cerrar cada tarea se marcan sus casillas en este archivo.

---

## 8. Indicadores

### 8.1 De producto

| KPI | Meta | Cómo se mide | Valor actual |
|---|---|---|---|
| Secciones obligatorias en orden | 8 de 8 | Índice del PDF | 2 de 8 equivalentes |
| Páginas de cuerpo | 12 a 15 (meta 14) | PDF | 12 (A1) |
| Referencias científicas verificadas | 12 o más (meta 14 a 16) | `referencias.tex` | 8 |
| Objetivos con un verbo y una conclusión | 100 % | 7.4 y 7.9 | 0 |
| No linealidades modeladas y usadas en algún escenario | 8 o más | Tabla 2.7 | 4 |
| Pico de corriente frente al límite del driver | No supera $I_{max}$ en ninguna corrida | CSV | 20,3 A y 23,9 A sin límite |
| Puntos de operación linealizados | 6 o más | 3.2 | 1 |
| Error de Model Linearizer frente al Jacobiano | Menor a 1e-6 | `validacion.csv` | 4e-14 con `linearize` |
| Estructuras identificadas comparadas | 4 o más, más caja gris | 4.4 | 0 |
| Ajuste NRMSE en validación (lineal / NARX) | 90 % / 95 % o más | `compare` | sin datos |
| Error de la caja gris en $K_t$, $R$, $I_w$ | Menor al 5 % | 4.6 | sin datos |
| Controladores comparados con las mismas métricas | 3 o más (PID, LQR, LQI) | Tabla maestra | 2, solo en Python |
| Tasa de éxito en Monte Carlo con IC 95 % | LQI de 99 % o más; PID con su IC | CSV | PID 81,5 %, LQR 100 % (N=200, sin límite de corriente) |
| Velocidad final de la rueda con sesgo de 1° (LQI) | Bajo 100 rpm | E3 | LQR: unos −2900 rpm |
| Voltaje permanente con sesgo de 1° (LQI) | Bajo 1 V | E3 | LQR: unos 10 V |
| Corridas de Monte Carlo por controlador | 500 o más | CSV | 200 |
| Escenarios simulados | 9 de 9 | 6.1 | 4 |
| Diagramas Simulink en el informe | 3 o más | PDF | 2 |
| Resultados escritos a mano en §6 y §7 | 0 | `valores.tex` | sin medir |
| Observaciones del A1 con trazabilidad | 100 % | Anexo A | 0 |

### 8.2 De código (las reglas de la sección 4)

| KPI | Meta | Cómo se mide | Valor actual |
|---|---|---|---|
| Tests sin comentario de qué evalúan | 0 | Script de revisión | 9 (Python) |
| Funciones y métodos sin comentario de intención | 0 | Script y lectura | 8 (Python) |
| Símbolos prohibidos (emojis, rayas, flechas, separadores) en código y docs del repo | 0 | Script | 1 (`docs/PLAN.md`) |
| `TODO`, `FIXME` o código comentado | 0 | Script | 0 |
| Lugares con números de diseño repetidos como literales | 0 | Búsqueda en el código | 6 (4 en `cubo.py`, 2 en `Cubo.m`) |
| Archivos de más de unas 400 líneas | 0 | `wc -l` | 0, con `cubo.py` en 390 |
| Parámetros del modelo sin escenario que los use | 0 | Tabla 2.7 | sin medir |
| Documentos de proceso dentro del repo | 0 | Revisión | 1 (`docs/PLAN.md`) |
| Hilos de revisión sin respuesta al fusionar | 0 | GitHub | sin medir |
| Tests en verde | 100 % | `pytest`, `runtests` | 9 de 9 y 10 de 10 |
| Error máximo Python, MATLAB y Simulink | Menor a 1e-6 en los casos deterministas | `validacion.csv` | 1e-9 o menos |
| Reproducción desde un clon limpio por otro integrante | Hecha | 9.3 | no hecha |

---

## 9. Riesgos y orden de recorte

| Riesgo | Prob. | Impacto | Mitigación |
|---|---|---|---|
| Con el límite de corriente el PID falla en E1 o E2 | Media | Alto | Re-sintonizar con el criterio del pico de corriente (5.1); si aun así falla, es un resultado para la Discusión |
| No hay System Identification Toolbox | Baja a media | Medio | Plan B en Python (4.8) |
| El Monte Carlo en MATLAB o Simulink es lento | Media | Medio | Simulador MATLAB vectorizado (validado contra Simulink) o `parsim`; N=500 |
| La limpieza de la fase 1 cambia resultados sin querer | Media | Alto | Línea base de 1.1 y comparación en 1.9; un commit por cambio |
| No llega el feedback del A1 | Media | Medio | Aplicar el feedback conocido y dejar constancia en el Anexo A |
| El profesor no aprobó el cambio de sistema | Baja | Muy alto | Preguntarlo en el mismo correo de 0.7 |
| El informe pasa de 15 páginas | Alta | Medio | Recortes de la sección 5 |
| La hoja de datos del driver no confirma los valores | Media | Bajo | Usar los de la hoja que se encuentre o declararlos como supuesto |
| Conflictos de merge en `main.tex` o en los archivos de código | Media | Medio | Una rama por bloque y `main.tex` dividido en `secciones/` |
| Código generado con IA sin revisar entra al repo | Media | Alto | 9.1 en cada PR y 9.2 antes del último push |

**Orden de recorte** (lo primero que sale): MPC (5.8), estimador de Kalman (5.7), NARX (4.5, se deja lineal más caja gris), PID con lazo de rueda (5.3), optimización del PID (5.4).

**No se recorta nunca:** la limpieza de la fase 1, el límite de corriente, el Simulink del A2, el LQI, el Monte Carlo en MATLAB, la estructura de 8 secciones, las 12 referencias y la revisión final (9.2).

---

## 10. Listas de verificación

### 10.1 Antes de cada commit y de cada PR (código)

- [ ] ¿Cada función, método, clase y subsistema de Simulink tiene su comentario de intención en español, sin tildes? [H1]
- [ ] ¿Cada test empieza con su comentario de qué evalúa y qué fallo atraparía? ¿Las auxiliares de los tests también tienen el suyo? [H2]
- [ ] ¿Cada afirmación de los comentarios nuevos se comprobó contra el código? ¿Sin números volátiles? [H3]
- [ ] ¿Cero emojis, rayas, flechas, separadores, `TODO`, código comentado, adjetivos de folleto y parámetros sin uso? [H4]
- [ ] ¿La validación está solo en los bordes (CSV de entrada, datasets)? [H5]
- [ ] ¿El cambio entra en el alcance del Avance 2 y borra lo que reemplaza? [H6]
- [ ] ¿Ningún archivo pasa de unas 400 líneas ni es diminuto? [H7]
- [ ] ¿Comentarios en español y ASCII, con símbolos solo en el texto visible de las figuras? [4.1]
- [ ] ¿Los tests están en verde? [4.10]
- [ ] ¿Los números de diseño están definidos una vez, con su criterio? [G5][G25]
- [ ] ¿Python y MATLAB siguen coincidiendo (`validar()` en verde)? [4.12]
- [ ] ¿El autor leyó entero cada archivo que sube y lo ejecutó? [H12]

### 10.2 Antes de entregar (informe)

- [ ] 8 secciones en el orden obligatorio, sin preguntas del enunciado como títulos.
- [ ] Objetivo general con un verbo; específicos con un verbo y una conclusión cada uno.
- [ ] Subsistemas con flujo de variables, en figura y en texto.
- [ ] Ecuaciones con todas las no linealidades y la tabla de parámetros con fuentes.
- [ ] Parámetros, $T_s$ y dataset justificados.
- [ ] Linealización: Jacobiano, Model Linearizer y varios puntos de operación.
- [ ] System ID: dataset, preprocesamiento, estructuras, validación y residuos.
- [ ] PID con criterio de sintonía y la razón para descartar Ziegler-Nichols.
- [ ] LQR y LQI justificados y comparados con el PID (bonificación).
- [ ] Diagramas Simulink de la planta, del driver y los sensores, y del controlador.
- [ ] Métricas: tr, ts, Mp, MSE, IAE, ISE, ITAE, VRMS y tasa de éxito.
- [ ] Monte Carlo con envolvente de error e intervalos de confianza.
- [ ] Discusión: avanzado frente al lineal; robustez del PID; error numérico, de modelo y de generalización.
- [ ] Trabajo futuro con SIL y HIL.
- [ ] 12 o más referencias científicas en IEEE, todas citadas.
- [ ] 12 a 15 páginas, sin `??`, sin frases duplicadas, sin resultados escritos a mano.
- [ ] Toda imagen ajena citada; todas las figuras y tablas referidas en el texto.
- [ ] Lo que el informe dice que el código usa, el código lo usa.

### 10.3 Antes del último push

- [ ] Revisión final completa (9.2) con cero hallazgos reales.
- [ ] Reproducción desde un clon limpio hecha por otro integrante (9.3).
- [ ] Tag `avance2`; el PDF del tag es el entregado.

---

## 11. Decisiones abiertas

| # | Decisión | Opciones | Recomendación | Decidido |
|---|---|---|---|---|
| 1 | Driver y límite de corriente | ESCON 50/5 (verificar 5 A continuos y 15 A de pico); otro driver; supuesto declarado | ESCON 50/5 con la hoja de datos citada | ESCON 50/5, 15 A de pico, 23,52 V de salida. |
| 2 | Modelo del límite de corriente | Limitador de voltaje en función de $\omega_w$; driver en modo corriente | Limitador de voltaje (simple y coherente con el modelo actual) | Límite de tensión en función de la fuerza contraelectromotriz. |
| 3 | Alcance del System ID | Lineal más caja gris; con NARX | Con NARX si está la toolbox | |
| 4 | Controlador de bonificación | LQR y LQI; más Kalman; más MPC | LQR y LQI seguros; Kalman y MPC solo si sobra | |
| 5 | N del Monte Carlo | 200; 500; 1000 | 500 (IC de ±4,4 puntos en el peor caso) | |
| 6 | Simulador del Monte Carlo | Simulink con `parsim`; MATLAB validado contra Simulink | MATLAB vectorizado si Simulink es lento | |
| 7 | Responsables | La propuesta de la sección 6 y de la sección 7 | Confirmar en 0.9 | |
| 8 | Python y MATLAB a la vez [H4] | Mantener ambos con su propósito declarado (4.12); dejar solo MATLAB y Simulink | Mantener ambos: la validación cruzada es un resultado del informe y ya se presentó en el A1 | **Sí: se mantienen los dos.** Ninguna funcionalidad queda en un solo lenguaje |
| 9 | `docs/PLAN.md` dentro del repo [H4] | Sacarlo del repo; dejar solo la parte técnica en el README | Sacarlo: es un documento de proceso; lo técnico (modelo, argumento de control) va al README o al informe | Mantener solo el modelo y el argumento de control en `docs/modelo.md`. |
| 10 | Autoría y mensajes de commit [H10] | Aplicar la regla H10; no aplicarla | | **No aplica:** el repo es interno del grupo y lo que se entrega es el informe |
| 11 | Hora límite y medio de entrega | | | Confirmar en 0.9 |

---

## 12. Comandos de referencia

```powershell
python -m pip install -r python/requirements.txt
```

```powershell
python -m pytest python -q
python python/entrega.py
```

```powershell
matlab -batch "cd matlab; assertSuccess(runtests('test_cubo')); CuboSimulink.validar();"
```

```powershell
cd informe; latexmk -xelatex main.tex
```

```powershell
python -I "C:\Users\cesla\AppData\Local\Claude-Data\claude_pzs8sxrjxfjjc\rpm\bb4b52ce\8583c67e\plugin_01LD1q7NkSg3WzuFKxEy8Fte\skills\cesarskill-programacion-codigolimpio\scripts\revision_final.py" .
```

```powershell
git diff --stat main...avance2
```

Después de la división de archivos (1.7), los comandos de Python y MATLAB cambian a los del punto de entrada nuevo; el README queda como la referencia.

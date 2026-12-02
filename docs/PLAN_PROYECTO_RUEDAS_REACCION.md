# Plan de proyecto — Modelación y Simulación de Sistemas Mecatrónicos
**Sistema del equipo:** Ruedas de reacción (reaction wheels) para control de actitud de un satélite
**Uso de este archivo:** contexto maestro para Claude. Cada tarea (T1.x, T2.x, T3.x) debe poder ejecutarse en un chat distinto leyendo SOLO este archivo + los artefactos que la tarea declare como entrada.
**Última actualización:** 2026-12-02 · **Estado:** borrador pendiente de visto bueno del usuario

---

## 0. Fuentes (Drive «Modelación y Simulación», carpeta compartida por aaron.aguilar@usach.cl)

| Qué | Archivo en Drive | ID |
|---|---|---|
| Enunciado Avance 1 (semestre ACTUAL, 2do 2026) | `Proyectos/Propuesta_Avance_1_Modelacion_2doSemestre2026.pdf` | 1FRWWw5n2BYkaR9PSb2QYfBeCpneePqOd |
| Enunciado Avance 2 (semestre ACTUAL) | `Proyectos/Propuesta_Avance_2_Modelacion_2doSemestre2026.pdf` | 1Worz31Gp0ztNKc2OwirTLKHiuON7ebTk |
| Enunciado Avance 1 (semestre pasado, 1er 2026) | `Propuesta_Avance_1_Modelacion_1erSemestre2026.pdf` | 1Vhf86IoCt2WM4WI_b9kFkMqIz9sizf0W |
| Enunciado Avance 2 (semestre pasado) | `Propuesta_Avance_2_Modelacion_1erSemestre2026.pdf` | 1ccjTidXMNLTEnhaujo5D7kICyTiV-dJ1 |
| Enunciado Entrega Final + defensa (semestre pasado; **aún no publicado para 2do 2026**) | `Propuesta_Entrega_Final_Modelacion1erSemestre2026.pdf` | 16f36e5PfzEmxFu3U0Wk3Zlvs7XnIhitM |
| **Rúbricas** Avance 1, Avance 2 y Presentación final | `Semestre 2/2026/Notas/Notas_Modelación_2doSemestre_2026.xlsx` (hojas «Avance 1 - Proyecto», «Avance 2 - Proyecto», «Presentación final - Proyecto») | 1DPUmaqu2RZc6T7BbMVny_8ukWpsfaKiA |
| Ejemplo trabajo alumnos: Mecanum (informe final, el más completo) | `Proyectos Alumnos/Informe_Final_Vehiculo_Mecanum_Formato_LaTeX_USACH.pdf` | 1LSkL3rEcNiHEzQYUmTycnf9a0u0_7NSF |
| Ejemplo: Robot balancín (Avance 1+2 en un solo doc, estructura por subsistemas, Euler-Lagrange, PID/cascada/MPC, Monte Carlo) | `Proyectos Alumnos/Proyecto_Modelacion_Robot_Asistente_Balacín-1.pdf` | 1n_WLn22bS-CVmiFCGfxethenUfX-0qex |
| Ejemplo: Belt feeder «Avance 3» (refinamiento de un subsistema del modelo) | `Proyectos Alumnos/Avance3.pdf` | 1gX3Rq0e5QQBwPJ6-F0bf3aXmAGoSbRAm |
| Ejemplos adicionales NO leídos aún | `Informe_Final_Invernadero_Hidroponico.pdf`, `Informe_Final_Cornejo_Portela_Sepúlveda.pdf` (en Proyectos Alumnos) | 19167O-RQEi1Q_XAGsClL0CQKPipXcJfO / 1fOMfNFAYzjWiv0mOgLhYTq6J9kNxh-r2 |
| Material de apoyo de clase (no leído aún) | `Clase_5_..._Sistemas_No_Lineales_y_Linealizacion...pdf`, `Non_Linear_Systems_and_Linearization.pdf`, `Linearization_Activity.pdf`, `clase4_21_07_2026*.slx/.m` (PID/MPC), `tanqueStateFcn.m` | ver Drive |

> **Aviso:** los videos de laboratorio (Clase_1_Lab_13-10-2026.mp4, Clase_2_Lab_27-10-2026.mp4…) no son legibles por mí; si el profe dio indicaciones orales sobre el proyecto, hay que anotarlas aparte.

## 1. Hechos clave del curso

- Curso: Modelación y Simulación de Sistemas Mecatrónicos, USACH. Profes teoría: Sabzalian, Rodríguez. Lab: Aaron Aguilar.
- **3 entregas de proyecto** (las 3 con nota propia en la hoja «Nota proyecto final»): Avance 1, Avance 2, Presentación final (informe final + defensa).
- Fechas del enunciado 2do 2026: Avance 1 = **29-nov-2026** (ya pasada según el PDF), Avance 2 = **27-dic-2026**. El usuario indica que su Avance 1 es el **día 15** (dic) → **confirmar con el profe/lab que la fecha vigente es 15-dic** (el PDF dice otra cosa). Final 2do 2026: sin fecha publicada. (Semestre pasado: informe 16-ago, defensas 18 y 25-ago, o sea ~5 días tras Avance 2 → conviene asumir que el final llega pegado al Avance 2.)
- Formato exigido en ambos avances: **PDF en LaTeX**, con portada institucional, citas IEEE o APA, simulaciones reproducibles en MATLAB/Simulink.
- Para el informe LaTeX existe el skill `informes-universidad` (portada/estructura/estilo USACH) → usarlo al redactar.
- Los equipos que sacaron nota máxima en tareas usaron: criterio estacionario explícito, código reproducible, discusión con límites de generalización (comentarios del profe en hoja «Notas»).
- Comentario recurrente del profe en Homework 2: querer **hilo conductor** (narrativa técnica) y no responder el enunciado como lista de preguntas; análisis integrador, no resultados sueltos.

## 2. ENTREGA 1 — «Aprendizaje y reconocimiento del sistema» (Avance 1)

**Fuente:** `Propuesta_Avance_1_Modelacion_2doSemestre2026.pdf` + rúbrica hoja «Avance 1 - Proyecto».
**Formato:** PDF LaTeX, portada institucional, artículo técnico, **10–12 páginas** sin portada ni bibliografía, **≥ 6 referencias** científicas (papers/libros/tesis), IEEE o APA.
**Fecha:** 15-dic (a confirmar; el PDF dice 29-nov).

### Rúbrica (7.0 pts)
| Criterio | Pts | Qué piden |
|---|---|---|
| Formato de entrega | 0.5 | Ordenado, redacción clara, figuras y ecuaciones bien presentadas |
| Cumplimiento de la propuesta | 1.5 | Desarrollar los 8 ítems del enunciado |
| Modelación y fundamentos teóricos | 2.0 | Sistema, subsistemas y fundamentos físicos/matemáticos bien fundamentados y explicados |
| Implementación / simulación | 1.5 | Modelo + **PID preliminar** funcional y coherente con el modelo, documentado |
| Resultados y análisis | 1.5 | Resultados claros, análisis coherente con la teoría |

### Los 8 ítems obligatorios del enunciado
1. Descripción general del sistema (propósito, aplicaciones, relevancia mecatrónica, **ilustraciones del sistema completo**)
2. Subsistemas y componentes principales + interacciones (**diagramas funcionales/esquemáticos**)
3. Principios físicos y fundamentos (electromecánico, térmico, energético…)
4. Modelos matemáticos desde literatura: **≥ 1 conjunto de EDOs**, cada parámetro explicado, fuente citada
5. Supuestos de modelación y consideraciones prácticas (realismo, limitaciones)
6. Posibles estrategias de control (descriptivo): PID, LQR/LQI, Fuzzy, redes neuronales, RL… con **hipótesis y comparación** de cuál conviene
7. Aplicación preliminar de un **PID** (MATLAB/Simulink; Simscape si corresponde) sobre una variable de interés. No se pide optimizar.
8. Referencias (≥ 6)

### Diseño del sistema (decisiones propuestas — **pendientes de visto bueno**)
- Alcance: **un eje** (1-DOF) del satélite con **una rueda de reacción**, con extensión opcional a 3 ejes solo como discusión (para no reventar el Avance 1).
- Variable a controlar con PID: **ángulo de actitud θ del satélite** (lazo externo) usando torque de la rueda; mínimo viable = control de **velocidad/torque de la rueda** (lazo interno motor).
- Modelo base (a documentar con cita): cuerpo `J_s·θ̈ = −τ_w + τ_d`; rueda `J_w·ω̇_w = τ_m − τ_fric`, con momento angular `H = J_w·ω_w`; motor DC/BLDC `L·di/dt = V − R·i − K_e·ω_w`, `τ_m = K_t·i`. Perturbaciones τ_d (gravity-gradient, solar, etc.).
- Hilo conductor hacia Avance 2: *lineal ideal → + fricción de Coulomb/viscosa, saturación de torque y de velocidad de la rueda, zona muerta, desaturación (momentum dumping)*. Dejar sembradas esas no linealidades en la sección de supuestos/limitaciones del Avance 1.
- Referencias candidatas (**verificar existencia y datos antes de citar**): Wertz «Spacecraft Attitude Determination and Control»; Sidi «Spacecraft Dynamics and Control»; Markley & Crassidis «Fundamentals of Spacecraft Attitude Determination and Control»; Wie «Space Vehicle Dynamics and Control»; Bialke «High Fidelity Mathematical Modeling of Reaction Wheel Performance» (AAS 1998); datasheets de ruedas comerciales (p. ej., fabricantes de CubeSat) para parámetros típicos; papers de control de actitud con PID/LQR/fuzzy en CubeSat.

### Tareas de la Entrega 1 (módulos independientes; ver §5 para el contrato entre ellos)

| ID | Tarea | Entrada | Salida (archivo) | Depende de |
|---|---|---|---|---|
| T1.0 | Setup: estructura de carpetas, plantilla LaTeX USACH, archivo de parámetros compartido, `refs.bib` vacío, convenciones | este .md | `/informe/`, `/matlab/`, `params_rw.m`, `refs.bib` | — |
| T1.1 | Revisión bibliográfica ≥ 8 fuentes (para llegar a ≥ 6 citables) + tabla de parámetros típicos de ruedas de reacción | T1.0 | `refs.bib`, `notas_biblio.md` (qué dice cada fuente, ecuación/valores usables) | T1.0 |
| T1.2 | Secciones 1–3: descripción general, subsistemas, principios físicos (+ figuras/diagramas funcionales) | T1.1 | `informe/sec01_descripcion.tex`, `sec02_subsistemas.tex`, `sec03_principios.tex`, `figs/*` | T1.1 |
| T1.3 | Sección 4–5: modelo matemático (EDOs, espacio de estados, función de transferencia, tabla de parámetros con significado físico) + supuestos y limitaciones | T1.1 | `sec04_modelo.tex`, `sec05_supuestos.tex`, `matlab/modelo_rw.m` (ecuaciones y `ss`/`tf`) | T1.1 |
| T1.4 | Sección 6: estrategias de control (tabla comparativa PID/LQR/LQI/Fuzzy/RN/RL con pros-contras para ruedas de reacción) + hipótesis de cuál usar | T1.1, T1.3 | `sec06_estrategias.tex` | T1.1 |
| T1.5 | Simulación del modelo en Simulink + PID preliminar (lazo ángulo → torque rueda), sintonía simple, gráficos de respuesta temporal, métricas básicas (ts, tr, Mp, error estacionario) | `params_rw.m`, `modelo_rw.m` | `matlab/pid_rw.m`, `simulink/rw_1eje.slx`, `figs/resp_*.png` + `resultados_a1.csv` | T1.3 |
| T1.6 | Sección 7: redactar PID preliminar + análisis de resultados (coherente con la teoría) | T1.5 | `sec07_pid.tex` | T1.5 |
| T1.7 | Ensamblado final: introducción/resumen, conclusiones, referencias, portada, compilación, checklist contra rúbrica (10–12 págs, ≥ 6 refs, figuras numeradas y referenciadas) | todo lo anterior | `informe/main.pdf` | T1.2–T1.6 |

T1.2, T1.3 y T1.4 se pueden hacer **en paralelo** (cada uno en su chat) una vez hecha T1.1; T1.5 solo necesita T1.3.

## 3. ENTREGA 2 — «Modelación avanzada (Data-Driven / No lineal) y diseño de control» (Avance 2)

**Fuente:** `Propuesta_Avance_2_Modelacion_2doSemestre2026.pdf` + rúbrica «Avance 2 - Proyecto».
**Fecha:** 27-dic-2026. **Formato:** PDF LaTeX, **12–15 págs**, **≥ 12 referencias**, ecuaciones, diagramas de bloques Simulink, tablas comparativas y figuras de respuesta temporal; **simulaciones reproducibles**. Hay que **incorporar retroalimentación del Avance 1 y reestructurar** el documento.

**Estructura obligatoria** (en este orden): Introducción → Identificación de problemas → Objetivos → Modelación avanzada → (Selección de parámetros) → Diseño de control → Simulación y validación → Discusión y análisis → Conclusiones y trabajo futuro → Referencias.

### Rúbrica (7.0 pts)
Formato 0.5 · Cumplimiento de estructura 1.5 · Modelación avanzada y fundamentos 2.0 (no linealidad, Euler-Lagrange, flujo de variables entre subsistemas, citas) · Diseño e implementación del controlador 1.5 (clásico bien implementado, sintonización justificada, Simulink coherente; PID/MPC + **bonificación**) · Simulación, validación y resultados cuantitativos 1.5 (ITAE, IAE, sobrepaso, VRMS, tasa de éxito; gráficos de respuesta, Monte Carlo, comparativas).

### Requisitos concretos
- Objetivo general con **1 solo verbo** en infinitivo; **1 verbo por objetivo específico**, medibles.
- Modelación: elegir **Data-Driven** (System Identification Toolbox: ARX/NARX, preprocesamiento justificado) y/o **No lineal** (fricción, saturación, zona muerta; Jacobiano/series de Taylor o *Model Linearizer*). Para ruedas de reacción lo natural: **no lineal + Euler-Lagrange/Newton-Euler**, y System ID como complemento sobre datos simulados del motor/rueda.
- Selección de parámetros: fuentes y valores típicos, tiempos de muestreo (continuo vs discreto), detalle del dataset si hay System ID.
- Control: PID sobre el modelo avanzado + método de sintonización explicado (Z-N, lugar de raíces, optimización). **Ojo (aprendido del ejemplo Mecanum):** si el sistema no tiene ganancia crítica, Z-N no aplica y hay que justificarlo.
- Métricas: ts, tr, Mp, MSE de estado estacionario, IAE/ISE/ITAE (+ VRMS, tasa de éxito en Monte Carlo según la rúbrica).
- Discusión: modelo avanzado vs lineal del Avance 1; robustez del PID ante no linealidades.
- **Bonificación:** controlador avanzado extra (LQR/LQI, Fuzzy/Fuzzy-PID, redes neuronales, RL, MPC…) justificado, sintonizado y comparado con el PID con las mismas métricas. Es aceptable que el equipo lo apunte desde ya.
- Conclusiones: proponer validación SIL/HIL como trabajo futuro.

### Tareas de la Entrega 2
| ID | Tarea | Salida | Depende de |
|---|---|---|---|
| T2.0 | Incorporar feedback del Avance 1; definir problemática y objetivos (verbo único) | `informe_a2/sec_problema.tex`, `sec_objetivos.tex` | Entrega 1 corregida |
| T2.1 | Modelo no lineal de rueda de reacción: fricción (Coulomb/viscosa/Stribeck), saturación de torque y velocidad, zona muerta, desaturación; subsistema motor/driver; Euler-Lagrange | `matlab/modelo_rw_nl.m`, `simulink/rw_nl.slx` | params_rw.m |
| T2.2 | Linealización (Jacobiano analítico + Model Linearizer) en punto de operación y comparación con el modelo del Avance 1 | `matlab/linealizacion_rw.m`, figs | T2.1 |
| T2.3 | System ID (opcional pero recomendado): generar/obtener dataset, preprocesar, ajustar ARX/NARX, validar | `matlab/sysid_rw.m`, `datos/*.csv` | T2.1 |
| T2.4 | Parámetros: tabla justificada con fuentes y tiempos de muestreo | `sec_parametros.tex` | T1.1 |
| T2.5 | Diseño y sintonía del PID sobre la planta avanzada (método explicado) | `matlab/pid_nl.m` | T2.1 |
| T2.6 | Controlador avanzado (bonificación): elegir 1 (sugerido LQR/LQI o Fuzzy-PID; MPC si da el tiempo) | `matlab/ctrl_avanzado.m` | T2.1, T2.5 |
| T2.7 | Batería de simulaciones + métricas (IAE/ISE/ITAE, ts, tr, Mp, MSE, VRMS) + Monte Carlo de perturbaciones/parámetros; exporta CSV | `matlab/validacion.m`, `resultados/*.csv`, `figs/*` | T2.5, T2.6 |
| T2.8 | Discusión (lineal vs no lineal; robustez), conclusiones, SIL/HIL como trabajo futuro | `sec_discusion.tex` | T2.7 |
| T2.9 | Ensamblado, ≥ 12 refs, 12–15 págs, reproducibilidad (README con orden de ejecución, como el Anexo A del ejemplo Mecanum), checklist rúbrica | `informe_a2/main.pdf` | todas |

## 4. ENTREGA 3 — Proyecto final (informe final + defensa oral)

**Fuente:** `Propuesta_Entrega_Final_Modelacion1erSemestre2026.pdf` (semestre pasado; asumir equivalente, **confirmar con el profe cuando salga el de 2do 2026**) + hoja «Presentación final - Proyecto».
- **Informe final:** sin módulos teóricos nuevos respecto del Avance 2, pero **refinamiento exhaustivo**: corregir TODAS las observaciones, pulir redacción/gráficos/análisis a estándar de publicación. Entrega por correo institucional: **PDF + carpeta comprimida con `.m` y `.slx`** que reproduzcan los resultados.
- **Defensa oral:** 20–25 min + 10 min de preguntas; **PPT oficial USACH obligatorio**, diapositivas numeradas, figuras/tablas rotuladas y citadas (Figura 1, Tabla 1…; recursos ajenos con cita), se recomiendan videos de simulaciones, diagramas de bloques y tablas comparativas. Llevar notebook.
- Estructura sugerida: portada → introducción/relevancia → modelación → estrategias de control → resultados → discusión (robustez, limitaciones) → conclusiones → bibliografía.
- Ponderación de la nota final: calidad técnica y correcciones del informe 50 % · dominio y claridad oral 30 % · respuestas a preguntas 10 % · cumplimiento de tiempos y formato institucional 10 %.
- Buena práctica del mejor ejemplo (Mecanum): **anexo de trazabilidad de observaciones** (observación previa → corrección → dónde está), anexo de reproducción de scripts y definición de métricas, tabla «verificado en simulación vs pendiente de validación física».

| ID | Tarea | Salida |
|---|---|---|
| T3.1 | Tabla de trazabilidad de feedback (A1 y A2) y corrección de cada punto | `anexo_trazabilidad.tex` |
| T3.2 | Pulido del informe (redacción, figuras exportadas desde MATLAB sin barras de herramientas, refs solo citadas, tablas desde CSV) | `informe_final/main.pdf` |
| T3.3 | Paquete reproducible (`.m`, `.slx`, README con orden de ejecución, CSV/PNG de salida) en .zip | `entrega_final.zip` |
| T3.4 | Presentación en PPT oficial USACH (+ videos de simulación) | `presentacion.pptx` |
| T3.5 | Guion de defensa, reparto de roles del equipo, banco de preguntas probables, ensayo con cronómetro (20–25 min) | `guion_defensa.md` |

## 5. Contrato de modularidad (para trabajar en chats separados)

Para que cada tarea se pueda hacer sola y todo encaje:
1. **Una sola fuente de verdad de parámetros:** `matlab/params_rw.m` define un struct `P` (J_s, J_w, K_t, K_e, R, L, τ_max, ω_max, b, T_c, Ts…). Toda simulación empieza con `P = params_rw();`. Cada parámetro lleva un comentario con su fuente (clave de `refs.bib`).
2. **Convenciones fijas:** SI; ángulo θ [rad]; velocidad rueda ω_w [rad/s]; torque de rueda τ_w [N·m]; momento angular H [N·m·s]; signos (rueda reacciona opuesto al cuerpo) definidos en T1.3 y no se cambian.
3. **Interfaces:** cada script MATLAB expone una función con entradas/salidas documentadas (p. ej. `[t,y,u] = sim_rw(P, ctrl, dist)`); las métricas salen siempre por una única función `metricas(t,r,y,u)` para que A1 y A2 sean comparables.
4. **Salidas reproducibles:** las tablas del informe se generan desde CSV exportados por MATLAB; figuras exportadas a PNG/PDF por script, nunca capturas.
5. **Estructura de carpetas:** `/informe/` (main.tex + secciones + figs + refs.bib), `/matlab/`, `/simulink/`, `/datos/`, `/resultados/`, `/docs/` (este plan).
6. **Cada chat nuevo** debe: leer este .md → leer los archivos de entrada de su tarea → entregar los archivos de salida de su tarea → agregar una línea al registro de §6.

## 6. Registro de avance (actualizar al cerrar cada tarea)
| Tarea | Estado | Fecha | Notas |
|---|---|---|---|
| T1.0 | hecho | 2026-12-02 | Cambio: bibliografía en `informe/referencias.tex` (thebibliography, como pide la plantilla USACH) en vez de `refs.bib`. `matlab/params_rw.m` solo con valores citados; el resto en NaN [PEND]. |
| T1.1 | hecho | 2026-12-02 | 10 fuentes verificadas, ver `docs/notas_biblio.md` (pendientes: H_max de CubeWheel y año de la edición NASA SoA). |
| T1.2 | hecho | 2026-12-02 | `informe/secciones/sec01..03`. Quedan referencias cruzadas a `sec:modelo` y `sec:supuestos` que T1.3 debe definir. Portada con integrantes PENDIENTES. |
| T1.3 | hecho | 2026-12-02 | `sec04_modelo.tex`, `sec05_supuestos.tex`, `matlab/modelo_rw.m`, `matlab/verifica_modelo_rw.m` (salida en `resultados/verifica_modelo_rw.txt`, figura `informe/figuras/fig_modelo_pulso.png`). Modelo lineal de 4 estados (theta, dtheta, w_w, i), entradas V y tau_d. Parametros: solo la rueda esta citada; J_B, R, L, b, V_max son SUPUESTOS (A2 los identifica). Convencion: J_B es la inercia del cuerpo SIN rotor; tf theta/V es negativa; doble integrador en el origen. |
| T1.4 – T1.7 | pendiente | | |

**Plantilla:** el informe usa `Fancy_Analysis_Report` (`informe/analysis_orax.sty`), se compila con **XeLaTeX** (Fira Sans). Desviaciones: numeracion de secciones activada y margen inferior 3,2 cm para que el pie de ondas no tape texto. **Presupuesto de paginas:** el enunciado sugiere 10-12 sin portada ni bibliografia; con secs 1-5 ya hay 13 paginas -> en T1.7 hay que condensar (p. ej. secs 1-3).
| T2.x | pendiente | | |
| T3.x | pendiente | | |

## 7. Preguntas abiertas
- Fecha oficial real del Avance 1 (¿15-dic?) y del Final 2do 2026.
- ¿Integrantes del equipo y reparto de tareas?
- ¿Eje único con una rueda, o se espera arreglo de 3-4 ruedas? (propuesta: 1 eje en A1/A2; arreglo 3 ejes como extensión/discusión)
- ¿El profe dio indicaciones orales en los videos de lab sobre el proyecto?
- Tipo de motor de la rueda (DC con escobillas vs BLDC) y nivel de satélite (CubeSat) para fijar parámetros.
- Los enunciados de este semestre **dicen «Magíster… Ingeniería Mecánica»** en el encabezado: copiado tal cual del Drive; no afecta, pero la portada del informe debe seguir la plantilla USACH de Ing. Civil Mecatrónica.

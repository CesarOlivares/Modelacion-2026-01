# Fuentes del proyecto: cubo de reacción

Material reunido el 14-dic-2026 desde el Drive del ramo (carpeta compartida por el profesor de laboratorio) y desde fuentes técnicas verificadas en línea. Todo lo que no está verificado se marca como PENDIENTE.

## 1. Material del curso

| Documento | Qué aporta | Enlace |
|---|---|---|
| Enunciado Avance 1, 2.º sem. 2026 | 8 ítems obligatorios, 10 a 12 páginas, al menos 6 referencias, PDF en LaTeX con portada institucional | [Drive](https://drive.google.com/file/d/1FRWWw5n2BYkaR9PSb2QYfBeCpneePqOd/view) |
| Enunciado Avance 2, 2.º sem. 2026 | Estructura obligatoria, 12 a 15 páginas, al menos 12 referencias, bonificación por controlador avanzado, fecha 27-dic-2026 | [Drive](https://drive.google.com/file/d/1Worz31Gp0ztNKc2OwirTLKHiuON7ebTk/view) |
| Enunciado Entrega Final, 1.er sem. 2026 | Informe refinado + defensa de 20 a 25 min con PPT USACH; .m y .slx reproducibles | [Drive](https://drive.google.com/file/d/16f36e5PfzEmxFu3U0Wk3Zlvs7XnIhitM/view) |
| Rúbricas y notas, 2.º sem. 2026 | Rúbricas de A1, A2 y presentación final; comentarios del profesor a tareas anteriores | [Drive](https://drive.google.com/file/d/1DPUmaqu2RZc6T7BbMVny_8ukWpsfaKiA/view) |
| Clase 5: no linealidades y linealización | Equilibrio, Jacobiano, variables de desviación, Hartman-Grobman, ejemplo del péndulo invertido con autovalores | [Drive](https://drive.google.com/file/d/1lEPK9QYTS7bFicdTzrbkx5wDbtA1durs/view) |
| Clase 4: System ID y MPC | ARX, ARMAX, OE, NARX; validación cruzada; MPC con modelo identificado | [Drive](https://drive.google.com/file/d/16I6FXo8VqgyENhJMPRPPpENN9OXiIZNj/view) |
| Grabación lab. 27-10-2026 | Criterios de estabilidad (Routh, Nyquist, Bode, polos); indicaciones orales sobre informes | [Drive](https://drive.google.com/file/d/1vAjdB9mREsDdAdJPoXCAQqpadEUw3Kv9/view) |
| Grabación lab. 28-07-2026 (sem. anterior) | La bonificación premia un controlador avanzado que no se haya visto en el curso | [Drive](https://drive.google.com/file/d/1IV8B3J4B1uC3FFSac3xTN0Cby0sUyU9k/view) |
| Ejemplo alumnos: robot balancín | Antecedente más cercano al cubo: péndulo invertido, Euler-Lagrange, PID, cascada, MPC, Monte Carlo | [Drive](https://drive.google.com/file/d/1n_WLn22bS-CVmiFCGfxethenUfX-0qex/view) |
| Ejemplo alumnos: vehículo Mecanum | Mejor informe final: anexo de trazabilidad de observaciones, anexo de reproducción, Z-N no aplicable sin ganancia crítica | [Drive](https://drive.google.com/file/d/1LSkL3rEcNiHEzQYUmTycnf9a0u0_7NSF/view) |

### Rúbricas (7,0 puntos cada una)

- **Avance 1:** formato 0,5; cumplimiento de los 8 ítems 1,5; modelación y fundamentos 2,0; implementación del modelo y del PID preliminar 1,5; resultados y análisis 1,5.
- **Avance 2:** formato 0,5; estructura completa (Introducción, Identificación de problemas, Objetivos, Modelación avanzada, Diseño de control, Simulación, Discusión, Conclusiones) 1,5; modelación no lineal con subsistemas y flujo de variables 2,0; controlador con sintonía justificada y diagramas Simulink 1,5 más bonificación; métricas ITAE, IAE, sobrepaso, VRMS y tasa de éxito, con gráficos y Monte Carlo 1,5.

### Indicaciones y feedback del profesor que aplican al proyecto

1. Aplicar al menos un criterio de estabilidad, idealmente dos, y clasificar el sistema como asintóticamente estable, marginalmente estable o inestable (lab. 27-10).
2. No usar las preguntas del enunciado como títulos: escribir un informe con hilo conductor (HW2, lab. 27-10).
3. Citar toda imagen ajena y usar figuras del sistema real (lab. 27-10).
4. Elegir las ganancias con un criterio de diseño explícito; en HW2 se descontó por ganancias PD y PID elegidas sin criterio.
5. Mantener coherencia entre secciones: misma planta y mismos parámetros en todo el informe (HW2, otro grupo).
6. Revisar frases duplicadas antes de entregar (HW2 del equipo).
7. Encabezado del código actualizado y comentarios que expliquen por qué se tomó cada decisión (Quiz 2 del equipo).
8. Criterio estacionario explícito y código reproducible; distinguir error numérico, error de modelo y límites de generalización (Quiz 1).
9. Avance 2: incorporar el feedback del Avance 1 y proponer validación SIL o HIL como trabajo futuro.

## 2. Fuentes técnicas verificadas

| Clave | Referencia | Uso en el proyecto |
|---|---|---|
| gajamohan12 | M. Gajamohan, M. Merz, I. Thommen, R. D'Andrea, "The Cubli: A cube that can jump up and balance", IEEE/RSJ IROS 2012, pp. 3722-3727. [DOI 10.1109/IROS.2012.6385896](https://doi.org/10.1109/IROS.2012.6385896) | Sistema de referencia; prototipo de un eje que balancea sobre una arista; corrección de sesgo de sensores |
| gajamohan13 | M. Gajamohan, M. Muehlebach, T. Widmer, R. D'Andrea, "The Cubli: A reaction wheel based 3D inverted pendulum", ECC 2013, pp. 268-274. [DOI 10.23919/ECC.2013.6669562](https://doi.org/10.23919/ECC.2013.6669562) | Extensión a tres ejes (equilibrio sobre un vértice) |
| muehlebach17 | M. Muehlebach, R. D'Andrea, "Nonlinear analysis and control of a reaction-wheel-based 3-D inverted pendulum", IEEE TCST 25(1):235-246, 2017. [DOI 10.1109/TCST.2016.2549266](https://doi.org/10.1109/TCST.2016.2549266) | Control no lineal del Cubli; trabajo futuro |
| bobrow20 | F. Bobrow, B. A. Angelico, P. S. P. da Silva, "The Cubli: Modeling and nonlinear control utilizing unit complex numbers", arXiv:2009.14625, 2020. [DOI 10.48550/arXiv.2009.14625](https://arxiv.org/abs/2009.14625) | **Ecuaciones de movimiento de un eje (ec. 11), parámetros (Tab. I) y fricción (Tab. II, ec. 36)**; linealización por realimentación |
| spong01 | M. W. Spong, P. Corke, R. Lozano, "Nonlinear control of the reaction wheel pendulum", Automatica 37(11):1845-1851, 2001. [DOI 10.1016/S0005-1098(01)00145-5](https://doi.org/10.1016/S0005-1098(01)00145-5) | Péndulo de rueda de reacción, antecedente directo |
| block07 | D. J. Block, K. J. Åström, M. W. Spong, *The Reaction Wheel Pendulum*, Morgan & Claypool, 2007. [DOI 10.2200/S00085ED1V01Y200702CRM001](https://doi.org/10.2200/S00085ED1V01Y200702CRM001) | Modelado, estabilización y levantamiento del péndulo de rueda de reacción |
| maxon10 | maxon motor, *EC 45 flat ∅45 mm, bürstenlos, 50 Watt*, catálogo abril 2010, p. 194. [PDF](https://www.mikrocontroller.net/attachment/127616/EC-45-flat-339285_10_DE_194_V1.pdf) | **Parámetros del motor (n.º 251601, 24 V)** |
| ogata10 | K. Ogata, *Modern Control Engineering*, 5.ª ed., Prentice Hall, 2010 | PID, Routh, Nyquist, LQR |

Fuentes de contexto que se pueden reutilizar del enfoque anterior (ruedas de reacción en satélites): Wie 2008, Markley y Crassidis 2014 (detalle en el historial de git, `docs/notas_biblio.md`).

Candidatas para llegar a 12 referencias en el Avance 2 (PENDIENTE verificar): Frontiers in Control Engineering 2026 (péndulo de rueda de reacción, asignación de polos frente a LQR); Kybernetika 2015 (LQR, MPC lineal y no lineal en una bicicleta con rueda de reacción); PLOS ONE 2024 (comparación LQR, modos deslizantes y backstepping en péndulos); Åström y Murray, *Feedback Systems*; Franklin, Powell y Emami-Naeini, *Feedback Control of Dynamic Systems*.

## 3. Parámetros del modelo

| Símbolo | Valor | Unidad | Fuente |
|---|---|---|---|
| Lado del cubo $l$ | 0,15 | m | bobrow20 Tab. I |
| Masa de la estructura $m_s$ | 0,70 | kg | bobrow20 Tab. I |
| Masa de la rueda $m_w$ | 0,15 | kg | bobrow20 Tab. I |
| Inercia de la estructura en su centro de masa $I_s$ | 3,75e-3 | kg m² | bobrow20 Tab. I |
| Inercia de la rueda $I_w$ | 1,25e-4 | kg m² | bobrow20 Tab. I |
| Fricción de Coulomb $\tau_c$ | 2,46e-3 | N m | bobrow20 Tab. II |
| Fricción viscosa $b_w$ | 1,06e-5 | N m s/rad | bobrow20 Tab. II |
| Arrastre aerodinámico $c_d$ | 1,70e-8 | N m s²/rad² | bobrow20 Tab. II |
| Resistencia $R$ | 0,978 | Ω | maxon10, n.º 251601 |
| Inductancia $L$ | 0,573 | mH | maxon10 |
| Constante de torque $K_t$ (= $K_e$ en SI) | 33,5 | mN m/A | maxon10 |
| Tensión nominal $V_{max}$ | 24 | V | maxon10 |
| Corriente nominal (continua) | 2,36 | A | maxon10 |
| Velocidad en vacío a 24 V | 6700 | rpm | maxon10 |
| Inercia del rotor del motor | 135 | g cm² | maxon10 (no se suma: bobrow20 no aclara si $I_w$ la incluye) |

El modelo conserva los parámetros del catálogo maxon de 2010 que se usaron en el Avance 1. La ficha publicada para la referencia 251601 indica 2,33 A continuos, frente a los 2,36 A del catálogo de 2010. Para interpretar el Avance 2, 2,36 A corresponde a la condición histórica simulada y 5 A corresponde al límite continuo del driver. [Ficha maxon 251601](https://www.maxongroup.com/maxon/view/product/251601) · [Catálogo de 2010](https://www.mikrocontroller.net/attachment/127616/EC-45-flat-339285_10_DE_194_V1.pdf)

Derivados: $d = l\sqrt2/2 = 0{,}106$ m; $m g d = 0{,}885$ N m; $\bar I = I_s + (m_s+m_w)d^2 = 1{,}331\times10^{-2}$ kg m².

### Límites del actuador para el Avance 2

El controlador simulado es el [maxon ESCON 50/5, n.º 409510](https://www.maxongroup.com/maxon/view/product/control/4-Q-Servokontroller/409510). Según la [referencia de hardware, sección 2.1, p. 7](https://www.maxongroup.com/medias/sys_master/root/9350561792030/409510-ESCON-50-5-Hardware-Reference-En.pdf#page=7), admite alimentación nominal de 10 a 50 V, entrega 5 A continuos y admite un pico de 15 A durante menos de 20 s. La tensión máxima de salida es $0{,}98 V_{CC}$, equivalente a 23,52 V con una fuente de 24 V.

| Referencia de corriente | Corriente | Ángulo de igualdad de torques |
|---|---:|---:|
| Motor en régimen nominal | 2,36 A | 5,13° |
| Controlador en régimen continuo | 5 A | 10,92° |
| Controlador en régimen de pico | 15 A | 34,62° |

Los ángulos se calculan con $\arcsin(K_t I/(m g d))$ para una rueda inicialmente en reposo, sin perturbación. Expresan el balance instantáneo entre gravedad y torque motor. La recuperación dinámica depende también de la velocidad de la rueda y de la tensión disponible. El pico del controlador por sí solo no determina la corriente admisible del motor.

El Avance 1 conserva la fuente ideal de 24 V sin límite de corriente. El Avance 2 aplica el límite de pico y registra la corriente RMS hasta la caída o el final del ensayo. La comparación con la corriente nominal del motor sirve como indicador de esfuerzo. El modelo omite la dinámica térmica, la protección por tiempo de sobrecarga y la fricción del pivote.


## Sensores y adquisición del Avance 2

| Medición | Modelo a 500 Hz | Parámetro y procedencia |
|---|---|---|
| Inclinación estimada | Sesgo fijo más ruido gaussiano de 0,05° RMS | E3 impone +1°. La desviación es un supuesto de la estimación fusionada. Como escala, el [LSM6DSOX, tabla de características mecánicas](https://www.st.com/resource/en/datasheet/dm00557899.pdf#page=10) indica 70 µg/√Hz a ±2 g. En 100 Hz, cerca de la vertical, son unos 0,04° equivalentes. |
| Velocidad angular del cubo | Sesgo residual de +0,05°/s y ruido gaussiano de 0,038°/s RMS | La misma ficha indica ±1°/s de nivel de cero típico y 3,8 mdps/√Hz. Se supone un 5 % residual después de calibrar y un ancho de banda equivalente de 100 Hz. |
| Velocidad relativa | Ruido gaussiano de 0,05 rad/s RMS antes del redondeo a 0,3835 rad/s | [Encoder maxon MILE, 2048 impulsos/vuelta](https://www.maxongroup.com/medias/sys_master/root/8883954745374/EN-21-460-461.pdf#page=1), cuatro flancos por ciclo y conteo durante 2 ms. El ruido representa fluctuaciones del conteo y es supuesto. |
| Corriente | Ruido gaussiano de 0,01 A RMS y redondeo a 7,32 mA | Se supone una lectura bipolar de ±15 A con resolución de 12 bits y ruido del orden de un paso. No se atribuyen estos valores al fabricante. |

Las densidades de ruido se convierten a desviación estándar multiplicando por la raíz del ancho de banda equivalente. Las muestras son independientes entre canales e instantes. El modelo aproxima el conteo con una cuantización de la velocidad instantánea y el ADC con una resolución uniforme sin recorte adicional. El encoder es una referencia de resolución. El montaje mecánico y la calibración quedan pendientes de verificación experimental.

Python genera las perturbaciones de E1, E2, E3 y E8 con semilla 42. MATLAB y Simulink leen el mismo registro y cuantizan las señales locales. El Monte Carlo usa semillas separadas para los parámetros y las mediciones. En E8 se evalúan 2 y 4 ms de latencia efectiva de cálculo y actualización del puente. La resolución de PWM y la zona muerta quedan fuera del modelo por falta de medidas.

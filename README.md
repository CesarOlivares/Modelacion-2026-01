# Modelación y Simulación de Sistemas Mecatrónicos, USACH 2026

El proyecto estudia cómo estabilizar un cubo sobre una arista con una rueda de reacción. Python sirve de referencia independiente para comprobar el modelo de MATLAB y el diagrama de Simulink. La validación se limita a simulaciones. El sistema no se ha probado en un prototipo físico.

## Avance 2 integrado

El [resumen de resultados](resultados/avance2/README.md) reúne las conclusiones, las condiciones de simulación y las tablas para Overleaf. La comparación principal usa 5 A y conserva el Avance 1 como referencia histórica.

| Carpeta | Contenido |
| --- | --- |
| [python](python/) | Planta, reguladores, escenarios, métricas y generación de resultados. |
| [matlab](matlab/) y [simulink](simulink/) | Modelo MATLAB, generador del diagrama y verificación de trayectorias. |
| [resultados/avance2](resultados/avance2/) | CSV, gráficos y tablas LaTeX del protocolo integrado. |
| [docs](docs/) | Modelo, diseño de control, identificación, fuentes y [plan del Avance 2](docs/plan-avance2.md). |
| [informe](informe/) | Informe y figuras de la rama de partida, conservados como referencia. |

### Reproducir la entrega integrada

Verificado con Python 3.11 y MATLAB R2024a Update 3 con Simulink. Ejecuta estos comandos desde la raíz del repositorio. Los escenarios y semillas figuran en [avance2.py](python/avance2.py).

~~~powershell
python -m pip install -r python/requirements.txt
python -m pytest python -q
python python/avance2.py
python python/figuras_avance2.py
python python/tablas_avance2.py
python python/validar_avance2.py
matlab -batch "addpath('matlab'); validarAvance2()"
~~~

Para repetir solo algunos escenarios, usa por ejemplo `python python/avance2.py --grupo repetidos`. El verificador reconstruye el modelo, exporta su diagrama y escribe la [validación integrada](resultados/avance2/validacion.csv).

## Ensayos de la rama de partida

La documentación siguiente conserva los procedimientos y archivos de la rama de César, incluidos ensayos con otros límites, duraciones y criterios. El directorio `resultados/avance2/` contiene las cifras de la comparación integrada.

### Reproducción desde la raíz del repositorio

Se usaron Python 3.12 y MATLAB R2025a con Simulink, Control System Toolbox, Simulink Control Design, System Identification Toolbox y Optimization Toolbox. Instala las dependencias de Python una vez con `python -m pip install -r python/requirements.txt`.

```powershell
python -m pytest python -q
python python/entrega.py
matlab -batch "cd matlab; CuboSimulink.validar(); Diseno.generar(); DisenoPID.generar(); Linealizacion.generar(); Identificacion.ejecutar(); assertSuccess(runtests({'test_cubo','test_linealizacion','test_identificacion','test_diseno'}));"
```

Python genera las figuras y los CSV de referencia. Las figuras nuevas se guardan en `resultados/`. MATLAB necesita `resultados/errores_sensores.csv`, `resultados/lineal_python.csv` y `resultados/validacion_python.csv`. Este último se regenera localmente y queda fuera de Git. La validación reconstruye `simulink/cubo.slx`, compara las trayectorias y guarda los errores en `resultados/validacion.csv`. Para abrir el diagrama directamente, incluye `matlab/` en la ruta de MATLAB.

### Modelo y ensayos

El estado contiene la inclinación respecto de la vertical, la velocidad angular del cubo, la velocidad relativa de la rueda y la corriente. El Avance 1 usa fricción viscosa y una fuente ideal limitada a ±24 V. El Avance 2 añade fricción de Coulomb, arrastre y el ESCON 50/5 con salida de ±23,52 V y límite de pico de ±15 A. El PID por asignación de polos se conserva como referencia. El selector de Simulink ofrece PID (1), LQR (2), PID con lazo de rueda (3) y LQI (4).

- [Parámetros y fuentes](docs/fuentes.md) y [ecuaciones del modelo](docs/modelo.md#modelo).
- [Planta y linealización](python/modelo.py), [Controladores](python/control.py), [escenarios, métricas y Monte Carlo](python/simulacion.py), [figuras](python/figuras.py) y [ejecución](python/entrega.py).
- [Modelo y control en MATLAB](matlab/Cubo.m) y [generación y validación de Simulink](matlab/CuboSimulink.m).

En el Avance 1, las métricas del ensayo con golpe usan el tramo anterior al impacto. En el Avance 2, E1 mide la recuperación sin golpe y E2 incluye los tres segundos completos con el impacto. La columna `ts_s` registra la última muestra fuera de ±0,5°. Para que una corrida tenga éxito, la inclinación debe permanecer por debajo de 45° en valor absoluto durante todo el ensayo y por debajo de 1° durante el último segundo.

- [Actuador](resultados/actuador_a2.csv). El ángulo de igualdad de torques se calcula en reposo. La recuperación dinámica también depende del giro de la rueda.
- [Métricas del Avance 2](resultados/metricas_a2.csv). La corriente RMS incluye las muestras hasta la primera caída. Se compara con los 2,36 A continuos del motor como referencia térmica.
- [Monte Carlo](resultados/montecarlo_a2.csv). Cada ensayo dura 5 s. Las medianas se calculan sobre las corridas exitosas. El pico global de corriente y el conteo de corridas con RMS superior a la nominal incluyen todas las corridas.

Python genera el muestreo de parámetros y las perturbaciones de los sensores. Los tres simuladores comparten el registro de perturbaciones del Avance 2 y aplican por separado la cuantización y el retardo. La [validación cruzada](matlab/Validacion.m) compara las cuatro componentes del estado y la tensión. La última orden retenida se compara hasta el último intervalo completo. El error se mide en los primeros 10 s de cada ensayo con tolerancia de 1e-6. Con la fricción completa los lazos tienen un polo inestable en reposo, así que el redondeo de punto flotante crece unas diez veces cada 2 s. En el ensayo de 20 s con sesgo y LQI llega a 1e-6 cerca de los 14 s, y a los 18,75 s cambia un escalón del encoder. La duración y el tiempo de caída se registran sobre el ensayo completo.

- [Linealización y rango de validez](docs/linealizacion.md) con seis velocidades de equilibrio.
- [Identificación del banco motor y rueda](docs/identificacion.md) con y sin inversión de giro.
- [Diseño, optimización y márgenes](docs/control.md) de los cuatro controladores.
- [Sensibilidad a Coulomb](resultados/sensibilidad_coulomb.csv) y [velocidad de vacío](resultados/velocidad_vacio.csv).

En [margenes_matlab.csv](resultados/margenes_matlab.csv), `margen_ganancia_dB` expresa el límite **inferior** de ganancia del PID del Avance 1. La transferencia de lazo cancela el cero de la planta con el integrador del PID para evaluar el cruce en frecuencia cero. El análisis de polos del sistema completo conserva el modo libre de la rueda.

Para compilar el [informe](informe/main.tex), ejecuta dos veces `xelatex main.tex` desde `informe/`.

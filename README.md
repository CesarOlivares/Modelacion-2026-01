# Modelación y Simulación de Sistemas Mecatrónicos, USACH 2026

El proyecto estudia cómo estabilizar un cubo sobre una arista con una rueda de reacción. Python sirve de referencia independiente para comprobar el modelo de MATLAB y el diagrama de Simulink. La validación se limita a simulaciones. El sistema no se ha probado en un prototipo físico.

## Reproducción desde la raíz del repositorio

Se usaron Python 3.12 y MATLAB R2025a con Simulink, Control System Toolbox y Simulink Control Design. Instala las dependencias de Python una vez con `python -m pip install -r python/requirements.txt`.

```powershell
python -m pytest python -q
python python/entrega.py
matlab -batch "cd matlab; assertSuccess(runtests('test_cubo')); CuboSimulink.validar();"
```

Python genera las figuras y los CSV de referencia. MATLAB necesita `resultados/lineal_python.csv` y `resultados/validacion_python.csv`. Este último se regenera localmente y queda fuera de Git. La validación reconstruye `simulink/cubo.slx`, compara las trayectorias y guarda los errores en `resultados/validacion.csv`. Para abrir el diagrama directamente, incluye `matlab/` en la ruta de MATLAB.

## Modelo y ensayos

El estado contiene la inclinación respecto de la vertical, la velocidad angular del cubo, la velocidad relativa de la rueda y la corriente. El Avance 1 usa fricción viscosa y una fuente ideal limitada a ±24 V. El Avance 2 añade fricción de Coulomb, arrastre y el ESCON 50/5 con salida de ±23,52 V y límite de pico de ±15 A. Ambos ensayos usan la misma sintonía de referencia para distinguir el efecto de la planta.

- [Parámetros y fuentes](docs/fuentes.md) y [ecuaciones del modelo](docs/modelo.md#modelo).
- [Planta y linealización](python/modelo.py), [PID y LQR](python/control.py), [escenarios, métricas y Monte Carlo](python/simulacion.py), [figuras](python/figuras.py) y [ejecución](python/entrega.py).
- [Modelo y control en MATLAB](matlab/Cubo.m) y [generación y validación de Simulink](matlab/CuboSimulink.m).

Las métricas del ensayo con golpe usan el tramo anterior al impacto. La columna `ts_s` registra la última muestra fuera de ±0,5°. Para que una corrida tenga éxito, la inclinación debe permanecer por debajo de 45° en valor absoluto durante todo el ensayo y por debajo de 1° durante el último segundo.

- [Actuador](resultados/actuador_a2.csv). El ángulo de igualdad de torques se calcula en reposo. La recuperación dinámica también depende del giro de la rueda.
- [Métricas del Avance 2](resultados/metricas_a2.csv). La corriente RMS incluye las muestras hasta la primera caída. Se compara con los 2,36 A continuos del motor como referencia térmica.
- [Monte Carlo](resultados/montecarlo_a2.csv). Cada ensayo dura 5 s. Las medianas se calculan sobre las corridas exitosas. El pico global de corriente y el conteo de corridas con RMS superior a la nominal incluyen todas las corridas.

Python genera el ruido angular y el muestreo de parámetros. La comparación entre los tres simuladores usa trayectorias sin ruido aleatorio.

En [margenes_matlab.csv](resultados/margenes_matlab.csv), `margen_ganancia_dB` expresa el límite **inferior** de ganancia del PID del Avance 1. La transferencia de lazo cancela el cero de la planta con el integrador del PID para evaluar el cruce en frecuencia cero. El análisis de polos del sistema completo conserva el modo libre de la rueda.

Para compilar el [informe](informe/main.tex), ejecuta dos veces `xelatex main.tex` desde `informe/`.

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

El estado contiene la inclinación respecto de la vertical, la velocidad angular del cubo, la velocidad relativa de la rueda y la corriente. El Avance 1 usa fricción viscosa. Los ensayos preliminares del Avance 2 añaden fricción de Coulomb y arrastre. La tensión se limita a 24 V en ambos sentidos. Todavía no se impone un límite de corriente.

- [Parámetros y fuentes](docs/fuentes.md) y [ecuaciones del modelo](docs/modelo.md#modelo).
- [Planta y linealización](python/modelo.py), [PID y LQR](python/control.py), [escenarios, métricas y Monte Carlo](python/simulacion.py), [figuras](python/figuras.py) y [ejecución](python/entrega.py).
- [Modelo y control en MATLAB](matlab/Cubo.m) y [generación y validación de Simulink](matlab/CuboSimulink.m).

Las métricas del ensayo con golpe usan el tramo anterior al impacto. La columna `ts_s` conserva la convención del Avance 1 y registra la última muestra fuera de la banda de medio grado. Las medianas de Monte Carlo corresponden a las corridas exitosas. El ruido angular y el muestreo de parámetros de Monte Carlo se generan en Python. La comparación entre los tres simuladores usa trayectorias sin ruido aleatorio.

En [margenes_matlab.csv](resultados/margenes_matlab.csv), `margen_ganancia_dB` expresa el límite **inferior** de ganancia del PID del Avance 1. La transferencia de lazo cancela el cero de la planta con el integrador del PID para evaluar el cruce en frecuencia cero. El análisis de polos del sistema completo conserva el modo libre de la rueda.

Para compilar el [informe](informe/main.tex), ejecuta dos veces `xelatex main.tex` desde `informe/`.

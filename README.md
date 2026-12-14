# Modelación y Simulación de Sistemas Mecatrónicos: proyecto 2026

Estabilización de un cubo sobre una arista con una rueda de reacción (Cubli de un eje). USACH, Ingeniería Civil Mecatrónica.

- `docs/PLAN.md`: reenfoque, modelo, argumento de control y tareas por entrega.
- `docs/fuentes.md`: material del curso, feedback del profesor, referencias verificadas y tabla de parámetros.
- `python/cubo.py`: modelo, linealización, PID, LQR, simulación, métricas y figuras. `python/test_cubo.py`: pruebas.
- `matlab/Cubo.m`: la misma implementación en MATLAB, generador de `simulink/cubo.slx` y validación cruzada. `matlab/test_cubo.m`: pruebas. Requiere Control System Toolbox y Simulink Control Design.
- `informe/`: informe LaTeX (plantilla Fancy Analysis Report, compilar con XeLaTeX dos veces).
- `resultados/`: métricas y validación en CSV generadas por los scripts.

Reproducir figuras y métricas (Python primero, porque MATLAB compara contra sus trayectorias):

```powershell
cd python; python cubo.py; python -m pytest test_cubo.py
```

```powershell
cd matlab; matlab -batch "Cubo.validar(); runtests('test_cubo')"
```

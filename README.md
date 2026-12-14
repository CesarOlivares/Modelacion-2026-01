# Modelación y Simulación de Sistemas Mecatrónicos: proyecto 2026

Estabilización de un cubo sobre una arista con una rueda de reacción (Cubli de un eje). USACH, Ingeniería Civil Mecatrónica.

- `docs/PLAN.md`: reenfoque, modelo, argumento de control y tareas por entrega.
- `docs/fuentes.md`: material del curso, feedback del profesor, referencias verificadas y tabla de parámetros.
- `python/cubo.py`: modelo, linealización, PID, LQR, simulación, métricas y figuras. `python/test_cubo.py`: pruebas.
- `matlab/`, `simulink/`: traducción a MATLAB y modelo Simulink (pendiente).
- `informe/`: informe LaTeX (plantilla Fancy Analysis Report, compilar con XeLaTeX dos veces).
- `resultados/`: métricas en CSV generadas por los scripts.

Reproducir figuras y métricas:

```powershell
cd python; python cubo.py; python -m pytest test_cubo.py
```

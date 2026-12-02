# Modelación y Simulación de Sistemas Mecatrónicos — Proyecto 2026

Control de actitud de un satélite (1 eje) con rueda de reacción. USACH, Ing. Civil Mecatrónica.

- `docs/PLAN_PROYECTO_RUEDAS_REACCION.md` — plan maestro, tareas por entrega y contrato entre módulos.
- `docs/notas_biblio.md` — fuentes verificadas y pendientes.
- `informe/` — informe LaTeX (`main.tex`, una sección por archivo en `secciones/`, `referencias.tex`).
- `matlab/params_rw.m` — única fuente de parámetros del proyecto.
- `simulink/`, `datos/`, `resultados/` — modelos, datasets y salidas.

Compilar (XeLaTeX, plantilla Fancy Analysis Report): `cd informe && xelatex main.tex` (dos veces).
Verificar el modelo: `cd matlab && matlab -batch "verifica_modelo_rw"`.

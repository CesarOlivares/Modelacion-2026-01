# Notas bibliográficas (T1.1)

Verificación hecha en línea el **2 de diciembre de 2026** (búsqueda web: existencia, autores, año, DOI/ISBN).
Las fuentes están en `informe/referencias.tex`. **No se leyó el texto completo de ninguna**; el uso en el informe
se limita a lo que la ficha bibliográfica o el resumen permiten afirmar. Antes de la entrega final conviene abrir
cada una y poner capítulo/página donde corresponda.

| Clave | Fuente | Verificado | Se usa para | Pendiente |
|---|---|---|---|---|
| wertz78 | Wertz (ed.), *Spacecraft Attitude Determination and Control*, Reidel, 1978 (ASSL 73), DOI 10.1007/978-94-009-9907-7 | autor, año, editorial, DOI | conservación de momento, perturbaciones ambientales | citar capítulo |
| sidi97 | Sidi, *Spacecraft Dynamics and Control*, Cambridge UP, 1997 | autor, año, editorial (ISBN consultado en catálogos con valores distintos → no se cita) | dinámica de actitud, perturbaciones | citar capítulo |
| markley14 | Markley y Crassidis, *Fundamentals of Spacecraft Attitude Determination and Control*, Springer, 2014, DOI 10.1007/978-1-4939-0802-8 | Springer, DOI | dinámica, sensores/actuadores, desaturación | citar capítulo; trae código MATLAB complementario |
| wie08 | Wie, *Space Vehicle Dynamics and Control*, 2.ª ed., AIAA, 2008, ISBN 978-1-56347-953-3 | catálogos | momento angular | citar capítulo |
| ogata10 | Ogata, *Modern Control Engineering*, 5.ª ed., Prentice Hall, 2010, ISBN 978-0-13-615673-4 | Pearson/catálogos; PID en cap. 8 | motor DC, PID (A1 §7) | citar capítulo |
| nasasoa | NASA SST, *State-of-the-Art of Small Spacecraft Technology: GNC* (web) | página existe | rangos de torque/almacenamiento (0,00023–0,3 N·m; 0,0005–8 N·m·s), ADCS integrados | **la edición/año no se confirmó**; abrir el PDF y fijar año/tabla |
| cubewheel | CubeSpace, *CubeWheel Brochure* (agosto 2016), cubesatshop.com | datos vía resumen de búsqueda | torque 0,23 mN·m, 60 g, ±8000 rpm | **H_max**: folleto 1,7 mN·m·s vs. páginas Gen 1/Gen 2 1,77 mN·m·s → abrir el PDF y confirmar. No declara inercia: `J_w = H_max/ω_max` es estimación |
| helmy23 | Helmy, Hafez, Ashry, *CubeSat attitude control via LQR*, J. Phys.: Conf. Ser. 2616, 012022 (2023), DOI 10.1088/1742-6596/2616/1/012022 | DOI | LQR con ruedas, 12 estados con corriente y velocidad de rueda (útil para A2) | leer texto completo |
| gong15 | Gong, tesis MS, San José State Univ., 2015 | PDF en sjsu.edu | banco 1-D, PID vs LQR (~8 % menos energía, resultado preliminar según su resumen) | leer: motor, parámetros reales |
| yang16 | Yang, arXiv:1603.09629 (2016) | arXiv | desaturación con magnetorquers | leer texto completo |

## Descartadas o sin verificar (no citadas)
- **Bialke, AAS 98-063 (1998)**: la búsqueda no encontró el paper; no se cita. Sigue siendo la referencia clásica para fricción de ruedas; intentar vía biblioteca USACH o AAS.
- Schaub–Alcorn–Allard (jitter por desbalance, AAS/AIAA 2016): existe, pero orden de autores y versión de revista sin confirmar.
- Schaub y Junkins, *Analytical Mechanics of Space Systems*: edición/año sin confirmar.

## Estado frente a la rúbrica
- Mínimo exigido en A1: 6 referencias. Hay **10**, todas citadas en el texto (secciones 1–3). Falta sumar las que traiga T1.4 (estrategias de control: fuzzy, RL, etc.).
- Para A2 se exigen 12: faltan al menos 2–4 más, idealmente papers de identificación de sistemas y de ruedas con fricción.

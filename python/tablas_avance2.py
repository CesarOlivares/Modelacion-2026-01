"""Prepara tablas LaTeX del texto principal y del anexo a partir de los CSV."""
import csv

from avance2 import SALIDA


def leer(nombre):
    with (SALIDA / f"{nombre}.csv").open(encoding="utf-8", newline="") as f:
        return list(csv.DictReader(f))


def num(valor, cifras=2):
    if valor == "":
        return r"\textemdash{}"
    return "$" + f"{float(valor):.{cifras}f}".replace(".", "{,}") + "$"


def tabla(nombre, formato, encabezado, filas):
    lineas = [rf"\begin{{tabular}}{{{formato}}}", r"\hline",
              " & ".join(encabezado) + r" \\", r"\hline"]
    lineas.extend(" & ".join(fila) + r" \\" for fila in filas)
    lineas.extend([r"\hline", r"\end{tabular}", ""])
    destino = SALIDA / "tablas"
    destino.mkdir(exist_ok=True)
    (destino / f"{nombre}.tex").write_text("\n".join(lineas), encoding="utf-8")


def main():
    nominal = leer("nominal")
    tabla(
        "golpe_5A", "lrrrrrr",
        ["Control", r"$t_s$ [s]", r"$M_p$ [$^\circ$]", "IAE [rad s]",
         r"$I_{\mathrm{RMS}}$ [A]", r"$E_{\mathrm{Cu}}$ [J]", r"$\omega_{\mathrm{res}}$ [rpm]"],
        [
            [r["controlador"], num(r["ts_s"], 3), num(r["Mp_deg"], 3),
             num(r["IAE_rad_s"], 4), num(r["i_RMS_A"]), num(r["E_cu_J"]), num(r["w_res_rpm"], 1)]
            for r in nominal if r["tope_A"] == "5.0" and r["etapa"] == "golpe"
        ],
    )
    fronteras = {(r["controlador"], r["tope_A"], r["variable"]): r["maximo_contiguo"]
                 for r in leer("fronteras")}
    controles = dict.fromkeys(k[0] for k in fronteras)
    tabla(
        "frontera_angular", "lrrrr",
        ["Control", "2,36 A", "5 A", "15 A", "Solo voltaje"],
        [[c, *(num(fronteras[c, i, "angulo_deg"])
               for i in ("2.36", "5.0", "15.0", "solo voltaje"))] for c in controles],
    )
    tabla(
        "golpes_repetidos", "lrrrrr",
        ["Control", "Golpes", "Contacto [s]", r"$|\omega|_{\max}$ [rpm]",
         r"$\omega_{\mathrm{res}}$ [rpm]", r"$E_{\mathrm{Cu}}$ [J]"],
        [
            [r["controlador"], r["golpes_recibidos"], num(r["caida_s"], 3),
             num(r["w_max_rpm"], 0), num(r["w_res_rpm"]), num(r["E_cu_J"])]
            for r in leer("golpes_repetidos")
        ],
    )
    tabla(
        "monte_carlo", "lrrrr",
        ["Control", "Recuperaciones", r"IC 95\,\% [\%]", "Contactos", r"Mediana $|\omega_{\mathrm{res}}|$ [rpm]"],
        [
            [r["controlador"], r["recupera"] + "/" + r["n"],
             f"[{num(r['IC95_inf_pct'], 1)}, {num(r['IC95_sup_pct'], 1)}]",
             r["caidas"], num(r["mediana_w_res_rpm"], 1)]
            for r in leer("monte_carlo")
        ],
    )


if __name__ == "__main__":
    main()

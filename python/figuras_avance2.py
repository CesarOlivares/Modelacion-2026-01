"""Figuras del protocolo común. Todas se construyen a partir de los CSV."""

import argparse
import csv
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from avance2 import GOLPES, SALIDA

ESTILO = {
    "PID": ("#9a461b", "-"),
    "PID-rueda": ("#6953a7", "--"),
    "LQR": ("#1766a8", "-."),
    "LQI": ("#14765c", ":"),
}
plt.rcParams.update({"font.size": 9.5, "axes.spines.top": False,
                     "axes.spines.right": False, "axes.labelcolor": "#243648",
                     "axes.titlecolor": "#243648", "axes.grid": True,
                     "grid.color": "#d1d8df", "grid.alpha": 0.55,
                     "axes.axisbelow": True, "savefig.facecolor":"white"})


def leer(carpeta, archivo):
    with (carpeta / (archivo + ".csv")).open(encoding="utf-8-sig", newline="") as f:
        return list(csv.DictReader(f))


def guardar(carpeta, nombre, fig):
    salida = carpeta / "figuras"
    salida.mkdir(exist_ok=True, parents=True)
    fig.savefig(salida / f"{nombre}.png", dpi=220, bbox_inches="tight")
    plt.close(fig)


def senal(filas, campo):
    return np.array([float(f[campo]) for f in filas])


def curva(ax, datos, campo, nombre):
    color, estilo = ESTILO[nombre]
    ax.plot(senal(datos,"t_s"), senal(datos,campo), label=nombre,
            color=color, linestyle=estilo, lw=1.55)


def leyenda(ax):
    ax.legend(loc="upper right", ncol=2, fontsize=8, frameon=True,
              facecolor="white", framealpha=0.94, edgecolor="#d1d8df")


def nominal(carpeta):
    filas = [f for f in leer(carpeta / "trayectorias","nominal") if float(f["tope_A"])==5]
    fig, axs = plt.subplots(2,2,sharex=True,figsize=(7.65,4.4), layout="constrained")
    campos = ("theta_deg","w_rpm","i_A","u_V")
    for nombre in ESTILO:
        datos=[f for f in filas if f["controlador"]==nombre]
        for ax, campo in zip(axs.flat,campos):
            curva(ax,datos,campo,nombre)
    for ax, y in zip(axs.flat,("Inclinación [°]","Rueda [rpm]","Corriente [A]","Voltaje [V]")):
        ax.set(ylabel=y, xlim=(0,5))
        ax.axvline(1.5,color="#7b8792",lw=0.8,ls=":",zorder=1)
    axs[0,0].axhspan(-.5,.5,color="#bedbd6",alpha=.42,zorder=0)
    axs[1,0].axhline(5,color="#7b8792",lw=.6)
    axs[1,0].axhline(-5,color="#7b8792",lw=.6)
    for ax in axs[1,:]:
        ax.set_xlabel("Tiempo [s]")
    leyenda(axs[0,0])
    guardar(carpeta,"comparacion_5A",fig)


def fronteras(carpeta):
    filas = leer(carpeta,"fronteras")
    fig, axs = plt.subplots(1,2,figsize=(8,3.7),layout="constrained")
    escenarios = ("2.36","5.0","15.0","solo voltaje")
    for ax, clave, etiqueta, tope in zip(axs,("angulo_deg","impulso_Nms"),
            ("Mayor ángulo recuperado [°]","Mayor impulso rechazado [N·m·s]"),(4,3)):
        posiciones = np.arange(tope)
        for j, (nombre, (color,_)) in enumerate(ESTILO.items()):
            alturas = [float(next(f["maximo_contiguo"] for f in filas
                                  if f["variable"]==clave and f["tope_A"]==i and f["controlador"]==nombre))
                       for i in escenarios[:tope]]
            ax.bar(posiciones+(j-1.5)*.19,alturas,width=.18,label=nombre,color=color)
        ax.set_xticks(posiciones, ("2,36 A","5 A","15 A","Solo V")[:tope])
        ax.set(ylabel=etiqueta, xlabel="Límite de corriente", ylim=(0,None))
        ax.grid(axis="x",visible=False)
    leyenda(axs[0])
    guardar(carpeta,"fronteras_recuperacion",fig)


def fases(carpeta, identificador, golpes=()):
    filas = leer(carpeta/"trayectorias",identificador)
    fig, axs = plt.subplots(2,1,figsize=(7.7,4.5),sharex=True,layout="constrained")
    ymax, xmax = (5,30) if golpes else (5,12)
    ymin = -5
    for nombre in ESTILO:
        datos = [f for f in filas if f["controlador"]==nombre]
        curva(axs[0],datos,"theta_deg",nombre)
        curva(axs[1],datos,"w_rpm",nombre)
        if abs(float(datos[-1]["theta_deg"])) >= 45:
            t_fin = float(datos[-1]["t_s"])
            y_fin = ymax-.6 if float(datos[-1]["theta_deg"]) > 0 else ymin+.65
            axs[0].scatter(t_fin,y_fin,marker="X",s=34,color=ESTILO[nombre][0],zorder=5)
            axs[0].annotate("Contacto", (t_fin,y_fin),xytext=(9,-3),textcoords="offset points",
                            color=ESTILO[nombre][0],fontsize=8)
    axs[0].axhspan(-.5,.5,color="#bedbd6",alpha=.45)
    axs[0].set(ylabel="Inclinación [°]",ylim=(ymin,ymax))
    axs[0].set_title("Vista ampliada cerca de la vertical", loc="left", fontsize=9)
    axs[1].set(ylabel="Rueda [rpm]",xlabel="Tiempo [s]",xlim=(0,xmax))
    if golpes:
        referencia = 6556.73  # Giro en vacío simulado a 23,52 V (velocidad_vacio.csv).
        axs[1].axhline(referencia, color="#7b8792", ls="--", lw=0.8)
        axs[1].text(xmax-0.4, referencia, "Giro en vacío", va="bottom", ha="right",
                    color="#4a5b6c", fontsize=8)
    for t in golpes or (1.5,):
        for ax in axs:
            ax.axvline(t,color="#7b8792",lw=0.55,ls=":",zorder=0)
    leyenda(axs[0])
    guardar(carpeta,identificador,fig)


def monte_carlo(carpeta):
    filas=leer(carpeta,"monte_carlo")
    corridas=leer(carpeta,"monte_carlo_corridas")
    fig, axs=plt.subplots(1,2,figsize=(8,3.7),layout="constrained")
    for j,nombre in enumerate(ESTILO):
        f=next(d for d in filas if d["controlador"]==nombre)
        centro=float(f["tasa_pct"])
        inf=float(f["IC95_inf_pct"]); sup=float(f["IC95_sup_pct"])
        axs[0].bar(j,centro,color=ESTILO[nombre][0],width=.65)
        barras=np.array([[max(0,centro-inf)],[max(0,sup-centro)]])
        axs[0].errorbar(j,centro,yerr=barras,fmt="none",color="#243648",capsize=3)
    muestras=[[abs(float(f["w_res_rpm"])) for f in corridas
              if f["controlador"]==n and f["recupera"]=="1"]
              for n in ESTILO]
    cajas=axs[1].boxplot(muestras,patch_artist=True,showfliers=False,showmeans=False,
                         medianprops={"color":"#243648","lw":1.35})
    for caja,(color,_) in zip(cajas["boxes"],ESTILO.values()):
        caja.set(facecolor=color,alpha=.65)
    axs[1].set_yscale("symlog",linthresh=10)
    for ax in axs:
        ax.set_xticks(range(len(ESTILO)) if ax is axs[0] else range(1,len(ESTILO)+1),list(ESTILO))
        ax.grid(axis="x",visible=False)
    axs[0].set(ylabel="Recuperación física [%]",ylim=(0,107))
    axs[1].set(ylabel="Velocidad residual en éxitos [rpm]",ylim=(0,None))
    axs[0].set_title("Éxitos e intervalo de Wilson al 95 %",fontsize=10)
    axs[1].set_title("Magnitud del giro al final",fontsize=10)
    guardar(carpeta,"monte_carlo",fig)

    datos=leer(carpeta/"trayectorias","monte_carlo_envolvente")
    fig, axs=plt.subplots(2,2,sharex=True,sharey=True,figsize=(7.7,4.1),layout="constrained")
    for ax,(nombre,(color,estilo)) in zip(axs.flat,ESTILO.items()):
        sub=[f for f in datos if f["controlador"]==nombre]
        if not sub:
            ax.set_title(nombre,loc="left",fontsize=10)
            ax.text(.5,.5,"Sin corridas recuperadas",transform=ax.transAxes,ha="center")
            continue
        ts=senal(sub,"t_s")
        ax.fill_between(ts,senal(sub,"p05_deg"),senal(sub,"p95_deg"),color=color,alpha=.25)
        ax.plot(ts,senal(sub,"p50_deg"),color=color,ls=estilo,lw=1.6)
        ax.axvline(1.5,color="#7b8792",ls=":",lw=.65)
        ax.set_title(nombre,loc="left",fontsize=10)
    for ax in axs[:,0]: ax.set_ylabel("Error angular [°]")
    for ax in axs[1,:]: ax.set_xlabel("Tiempo [s]")
    guardar(carpeta,"envolventes_monte_carlo",fig)


def diagrama(carpeta):
    r={f["controlador"]:f for f in leer(carpeta,"golpes_repetidos")}
    pid=r["PID"]
    tiempo = f"{float(pid['caida_s']):.2f}".replace(".", ",")
    eq=", ".join(n for n in ESTILO if n!="PID" and r[n]["recupera"]=="1")
    fig, ax=plt.subplots(figsize=(8.5,3.0),layout="constrained")
    ax.set(xlim=(0,1),ylim=(0,1))
    ax.set_axis_off()
    ax.text(.5,.96,"Acumulación y descarga de momento",ha="center",va="center",
            fontsize=13,weight="bold",color="#243648")
    ax.text(.5,.83,"Ensayo con golpes repetidos y límite de 5 A",ha="center",color="#4a5b6c")
    for yy, color, a, b, c in (
        (.60,"#f3e6db","Golpes sucesivos\ncon PID angular",
         "Aumenta el giro\nresidual de la rueda",
         f"Contacto a los {tiempo} s\n"
         f"Pico de {float(pid['w_max_rpm']):.0f} rpm"),
        (.31,"#deeee8","Control con\nmedición de rueda",
         "El cubo compensa\ny descarga la rueda",
         "Completan 30 s\n" + eq),
    ):
        for xx, msg in zip((.16,.50,.84),(a,b,c)):
            ax.text(xx,yy,msg,ha="center",va="center",fontsize=9.5,
                    color="#243648",bbox={"boxstyle":"round,pad=.55","fc":color,"ec":"#c2ccd6"})
        for x0,x1 in ((.29,.37),(.63,.71)):
            ax.annotate("",(x1,yy),(x0,yy),arrowprops={"arrowstyle":"->","lw":1.15,"color":"#60798b"})
    ax.text(.5,.08,"Mantener la rueda lejos de su límite conserva margen para el siguiente golpe.",
            ha="center",va="center",fontsize=8.5,color="#4a5b6c")
    guardar(carpeta,"diagrama_descarga",fig)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--datos",type=Path,default=SALIDA)
    args=parser.parse_args()
    nominal(args.datos)
    fronteras(args.datos)
    fases(args.datos,"repetidos",GOLPES)
    fases(args.datos,"sesgo")
    monte_carlo(args.datos)
    diagrama(args.datos)


if __name__=="__main__":
    main()

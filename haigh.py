from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

from stress_analysis import worst_fatigue


def plot_haigh(shaft, cases, diameter, material, safety,
               Kt_bending, q, ultimate_strength, output_path,
               pulsating_fatigue_strength=None):
    Rm = ultimate_strength / 1e6
    Re = material.yield_strength / 1e6
    sigma_u = material.fatigue_strength / 1e6
    Kf = 1 + q * (Kt_bending - 1)
    nu = safety.fatigue_factor

    # I figuren motsvarar brytpunkten ett pulserande lastfall
    # (sigma_min = 0), alltså sigma_m = sigma_a = sigma_ubp / 2.
    # Använd värde från FS när det finns; annars visas ingen
    # påhittad brytpunkt.
    if pulsating_fatigue_strength is None:
        knee = None
        sigma_m = np.array([0.0, Rm])
        fatigue_curve = np.array([sigma_u, 0.0])
    else:
        knee = pulsating_fatigue_strength / 2e6
        if not (0 < knee < sigma_u and knee < Rm):
            raise ValueError("Kontrollera värdet för pulserande utmattningsgräns.")
        sigma_m = np.array([0.0, knee, Rm])
        fatigue_curve = np.array([sigma_u, knee, 0.0])

    reduced = fatigue_curve / Kf
    permitted = reduced / nu
    x = np.linspace(0, Rm, 500)
    yield_line = np.maximum(0, Re - x)

    fig, ax = plt.subplots(figsize=(10.5, 6.7))
    ax.fill_between(sigma_m, 0, permitted,
                    color="tab:green", alpha=0.13,
                    label="Område under utmattningskravet")
    ax.plot(x, Rm - x, color="0.20", lw=2,
            label=fr"Brottgräns $R_m={Rm:.0f}$ MPa")
    ax.plot(x, yield_line, color="tab:red", lw=2,
            label=fr"Flytgräns $R_e={Re:.0f}$ MPa")
    ax.plot(sigma_m, fatigue_curve, color="tab:green", lw=2.5,
            label="Utmattningsgräns (styckvis)" if knee is not None
            else "Utmattningsgräns (linjär illustration)")
    ax.plot(sigma_m, reduced, color="darkorange", lw=2.5,
            label=fr"Reducerad utmattningsgräns $/K_f$ ($K_f={Kf:.3f}$)")
    ax.plot(sigma_m, permitted, color="black", ls="--", lw=2,
            label=fr"Säkerhetsgräns $n_u={nu:g}$")

    colors = {"acceleration": "tab:blue",
              "braking": "tab:red",
              "cornering": "tab:green"}
    markers = {"acceleration": "o",
               "braking": "s",
               "cornering": "^"}
    labels = {"acceleration": "Acceleration",
              "braking": "Bromsning",
              "cornering": "Kurvtagning"}

    for name, case_loads in cases.items():
        _, _, sigma_nominal, _ = worst_fatigue(
            shaft, {name: case_loads}, material,
            main_diameter=diameter,
            Kt_bending=Kt_bending, q=q,
        )
        amplitude = sigma_nominal / 1e6
        ax.scatter(0, amplitude, color=colors.get(name, "tab:purple"),
                   marker=markers.get(name, "o"), s=110,
                   edgecolors="white", linewidths=1.1, zorder=6,
                   label=f"{labels.get(name, name)}: {amplitude:.1f} MPa")

    ax.set_xlim(-0.09 * Rm, 1.07 * Rm)
    ax.set_ylim(0, 1.07 * Rm)
    ax.set_xlabel(r"Medelspänning $\sigma_m$ [MPa]")
    ax.set_ylabel(r"Nominell spänningsamplitud $\sigma_a$ [MPa]")
    ax.set_title(f"Haighdiagram – materialgränser och utmattning\n"
                 f"D = {diameter * 1000:.2f} mm")
    ax.grid(alpha=0.22)
    ax.legend(loc="upper right", fontsize=9, framealpha=0.96)

    if knee is not None:
        note = ("Styckvis kurva med brytpunkt från antaget "
                "pulserande utmattningsvärde – verifiera mot FS.")
    else:
        note = "Ingen pulserande utmattningsgräns angiven; ingen brytpunkt antas."
    fig.text(0.13, 0.01,
             f"Roterande böjning: σm = 0  |  Kf = {Kf:.3f}.  {note}",
             fontsize=8.5, color="0.35")

    output = Path(output_path)
    output.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(output, dpi=250, bbox_inches="tight")
    plt.close(fig)

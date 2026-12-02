"""
ANALYSE_SCENARIOS.py

Etude statistique de 100 scenarios de pedalage.

Toutes les sources d'erreur sont activees simultanement.
Le programme analyse la dispersion des resultats et la precision
globale du capteur.
"""

import numpy as np
import pandas as pd
import matplotlib.pyplot as plt

from SIMULATION_FINAL import simuler_scenario


# ------------------------------------------------------------
# 1. PARAMETRES DE L'ANALYSE
# ------------------------------------------------------------

N_SCENARIOS = 100
GRAINE = 42
OBJECTIF_ERREUR = 2.0


# ------------------------------------------------------------
# 2. GENERATION DES SCENARIOS
# ------------------------------------------------------------

def generer_scenarios(nombre=N_SCENARIOS):

    rng = np.random.default_rng(GRAINE)

    resultats = []

    for i in range(nombre):

        resultat = simuler_scenario(rng)

        resultat["numero_scenario"] = i + 1

        # Erreur absolue en watts
        resultat["erreur_absolue_W"] = abs(
            resultat["erreur_signee_W"]
        )

        resultats.append(resultat)

    return pd.DataFrame(resultats)


# ------------------------------------------------------------
# 3. ANALYSE STATISTIQUE
# ------------------------------------------------------------

def analyser_resultats(df):

    erreurs = df["erreur_relative_moyenne_pct"]
    erreurs_w = df["erreur_absolue_W"]

    statistiques = {
        "Nombre de scenarios": len(df),

        "Erreur moyenne (%)": erreurs.mean(),
        "Erreur mediane (%)": erreurs.median(),
        "Ecart-type (%)": erreurs.std(),

        "Erreur minimale (%)": erreurs.min(),
        "Erreur maximale (%)": erreurs.max(),

        "Percentile 5 (%)": erreurs.quantile(0.05),
        "Percentile 95 (%)": erreurs.quantile(0.95),

        "Erreur absolue moyenne (W)": erreurs_w.mean(),
        "Erreur absolue maximale (W)": erreurs_w.max(),

        "Biais moyen (W)": df["erreur_signee_W"].mean(),

        "Scenarios sous 2 % (%)": (
            erreurs <= OBJECTIF_ERREUR
        ).mean() * 100,

        "Scenarios en saturation (%)": (
            df["sature"]
        ).mean() * 100,

        "Utilisation moyenne HX711 (%)": (
            df["utilisation_HX711_pct"]
        ).mean(),

        "Utilisation maximale HX711 (%)": (
            df["utilisation_HX711_pct"]
        ).max(),
    }

    return pd.Series(statistiques)


# ------------------------------------------------------------
# 4. EXECUTION DE L'ANALYSE
# ------------------------------------------------------------

scenarios = generer_scenarios()

statistiques = analyser_resultats(scenarios)


# ------------------------------------------------------------
# 5. AFFICHAGE DES RESULTATS
# ------------------------------------------------------------

print("\n========================================")
print("       ANALYSE DES 100 SCENARIOS")
print("========================================")

print("\nSTATISTIQUES GENERALES")
print("----------------------")

print(statistiques.round(3).to_string())


# ------------------------------------------------------------
# 6. ANALYSE DES CONDITIONS DE PEDALAGE
# ------------------------------------------------------------

print("\nCONDITIONS DE PEDALAGE")
print("----------------------")

print(
    f"Puissance moyenne : "
    f"{scenarios['puissance_reference_W'].mean():.1f} W"
)

print(
    f"Puissance minimale : "
    f"{scenarios['puissance_reference_W'].min():.1f} W"
)

print(
    f"Puissance maximale : "
    f"{scenarios['puissance_reference_W'].max():.1f} W"
)

print(
    f"Cadence moyenne : "
    f"{scenarios['cadence_rpm'].mean():.1f} rpm"
)

print(
    f"Force moyenne : "
    f"{scenarios['force_pic_N'].mean():.1f} N"
)

print(
    f"Temperature moyenne : "
    f"{scenarios['temperature_C'].mean():.1f} °C"
)


# ------------------------------------------------------------
# 7. CONCLUSION AUTOMATIQUE
# ------------------------------------------------------------

print("\nCONCLUSION DE L'ANALYSE")
print("-----------------------")

erreur_moyenne = statistiques["Erreur moyenne (%)"]
pourcentage_reussi = statistiques["Scenarios sous 2 % (%)"]
saturation = statistiques["Scenarios en saturation (%)"]

if erreur_moyenne <= OBJECTIF_ERREUR:

    print(
        "L'erreur moyenne respecte l'objectif de precision de 2 %."
    )

else:

    print(
        "L'erreur moyenne depasse l'objectif de precision de 2 %."
    )


if pourcentage_reussi >= 95:

    print(
        "Au moins 95 % des scenarios respectent l'objectif de 2 %."
    )

elif pourcentage_reussi >= 80:

    print(
        "La majorite des scenarios respecte l'objectif, "
        "mais la dispersion reste a examiner."
    )

else:

    print(
        "Une proportion importante des scenarios depasse "
        "l'objectif de precision de 2 %."
    )


if saturation == 0:

    print(
        "Aucune saturation du HX711 n'a ete detectee "
        "dans les scenarios simules."
    )

else:

    print(
        f"Attention : {saturation:.1f} % des scenarios "
        "presentent une saturation."
    )


print(
    "\nCette conclusion concerne les conditions et les hypotheses "
    "du modele simule, et non une validation experimentale du capteur."
)


# ------------------------------------------------------------
# 8. EXPORTATION DES RESULTATS
# ------------------------------------------------------------

scenarios.to_csv(
    "100_scenarios_resultats.csv",
    sep=";",
    decimal=",",
    index=False
)

statistiques.to_csv(
    "100_scenarios_statistiques.csv",
    sep=";",
    decimal=","
)


# ------------------------------------------------------------
# 9. GRAPHIQUE : DISTRIBUTION DES ERREURS
# ------------------------------------------------------------

plt.figure(figsize=(9, 5))

plt.hist(
    scenarios["erreur_relative_moyenne_pct"],
    bins=15,
    edgecolor="black"
)

plt.axvline(
    OBJECTIF_ERREUR,
    color="red",
    linestyle="--",
    label="Objectif : 2 %"
)

plt.axvline(
    erreur_moyenne,
    color="green",
    linestyle="-",
    label="Erreur moyenne"
)

plt.xlabel("Erreur relative (%)")
plt.ylabel("Nombre de scenarios")
plt.title("Distribution des erreurs sur 100 scenarios")
plt.legend()
plt.grid(axis="y", alpha=0.3)
plt.tight_layout()

plt.savefig(
    "100_scenarios_distribution.png",
    dpi=300
)


# ------------------------------------------------------------
# 10. GRAPHIQUE : ERREUR SELON LA PUISSANCE
# ------------------------------------------------------------

plt.figure(figsize=(9, 5))

plt.scatter(
    scenarios["puissance_reference_W"],
    scenarios["erreur_relative_moyenne_pct"],
    alpha=0.7
)

plt.axhline(
    OBJECTIF_ERREUR,
    color="red",
    linestyle="--",
    label="Objectif : 2 %"
)

plt.xlabel("Puissance de reference (W)")
plt.ylabel("Erreur relative (%)")
plt.title("Erreur du capteur selon la puissance")
plt.legend()
plt.grid(alpha=0.3)
plt.tight_layout()

plt.savefig(
    "100_scenarios_puissance.png",
    dpi=300
)


# ------------------------------------------------------------
# 11. GRAPHIQUE : ERREUR POUR CHAQUE SCENARIO
# ------------------------------------------------------------

plt.figure(figsize=(10, 5))

plt.plot(
    scenarios["numero_scenario"],
    scenarios["erreur_relative_moyenne_pct"],
    marker="o",
    linestyle="none"
)

plt.axhline(
    OBJECTIF_ERREUR,
    color="red",
    linestyle="--",
    label="Objectif : 2 %"
)

plt.axhline(
    erreur_moyenne,
    color="green",
    linestyle="-",
    label="Erreur moyenne"
)

plt.xlabel("Numero du scenario")
plt.ylabel("Erreur relative (%)")
plt.title("Variation de l'erreur entre les 100 scenarios")
plt.legend()
plt.grid(alpha=0.3)
plt.tight_layout()

plt.savefig(
    "100_scenarios_variation.png",
    dpi=300
)


# ------------------------------------------------------------
# 12. FIN
# ------------------------------------------------------------

plt.show()

print("\nAnalyse des 100 scenarios terminee.")
print("Fichiers CSV et graphiques enregistres.")

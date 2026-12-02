
"""
analyse_simple.py

Analyse les performances du modele simplifie du capteur MEC-3900.

Le script compare :
1. le capteur ideal ;
2. chaque source d'erreur separement ;
3. la sensibilite a la variation du ratio de transfert ;
4. toutes les sources combinees ;
5. l'erreur en fonction de la puissance.
"""

import numpy as np
import pandas as pd
import matplotlib.pyplot as plt

from SIMULATION_FINAL import simuler_scenario, PARAMS


# ------------------------------------------------------------
# 1. REGLAGES DE L'ANALYSE
# ------------------------------------------------------------

N = 300
GRAINE = 42
LIMITE = 2.0
# ------------------------------------------------------------
# 2. SOURCES D'ERREUR ET PARAMETRES ASSOCIES
# ------------------------------------------------------------

SOURCES = {"Vitesse non constante": ["SIGMA_CADENCE_REL"],

    "Variation du ratio": ["SIGMA_RATIO_REL"],

    "Calibration": ["SIGMA_MASSE","SIGMA_LEVIER"],

    "Effet thermique": ["COEF_THERMIQUE"],

    "Derive du zero": ["DERIVE_ZERO","SIGMA_TEMP_TARE"],

    "Non-linearite": ["SIGMA_NONLINEARITE"],

    "Deplacement des jauges": ["SIGMA_DEPLACEMENT_JAUGE"],

    "Bruit electronique": ["BRUIT_V"],
}


def lancer_simulations(params=None, nombre=N, sans_erreurs=False):
    """
    Lance plusieurs scenarios aleatoires et retourne un DataFrame.

    params : dictionnaire des parametres a modifier
    nombre : nombre de scenarios
    sans_erreurs : desactive les erreurs aleatoires du capteur
    """

    rng = np.random.default_rng(GRAINE)
    resultats = []

    for i in range(nombre):
        resultats.append(
            simuler_scenario(
                rng,
                params=params,
                sans_erreurs=sans_erreurs
            )
        )

    return pd.DataFrame(resultats)


def calculer_resume(resultats):
    """
    Calcule les indicateurs permettant de comparer les simulations.
    """

    erreurs = resultats["erreur_relative_moyenne_pct"]

    return {
        "Erreur moyenne (%)": erreurs.mean(),
        "Pire erreur (%)": erreurs.max(),
        "Scenarios <= 2 % (%)": (erreurs <= LIMITE).mean() * 100,
        "Biais moyen (W)": resultats["erreur_signee_W"].mean(),
    }


# ------------------------------------------------------------
# 3. CAPTEUR IDEAL
# ------------------------------------------------------------

ideal = lancer_simulations(
    nombre=N,
    sans_erreurs=True
)

print("\n1. CAPTEUR IDEAL")
print("----------------")

print(
    "Erreur relative moyenne : "
    f"{ideal['erreur_relative_moyenne_pct'].mean():.3f} %"
)


# ------------------------------------------------------------
# 4. EFFET DE CHAQUE SOURCE D'ERREUR
# ------------------------------------------------------------

# Toutes les sources d'erreur sont initialement mises a zero.

tous_zero = {}

for liste_parametres in SOURCES.values():
    for nom_parametre in liste_parametres:
        tous_zero[nom_parametre] = 0.0


resultats_sources = {}

for nom_source, liste_parametres in SOURCES.items():

    # On part d'un modele sans erreurs.
    parametres = tous_zero.copy()

    # On reactive uniquement les parametres de la source etudiee.
    for nom_parametre in liste_parametres:
        parametres[nom_parametre] = PARAMS[nom_parametre]

    resultats = lancer_simulations(
        params=parametres,
        nombre=N
    )

    resultats_sources[nom_source] = calculer_resume(resultats)


table_sources = pd.DataFrame(resultats_sources).T

print("\n2. EFFET DE CHAQUE SOURCE D'ERREUR")
print("----------------------------------")
print(table_sources.round(2).to_string())

table_sources.to_csv(
    "sources_erreurs.csv",
    sep=";",
    decimal=","
)


# ------------------------------------------------------------
# 5. SENSIBILITE A LA VARIATION DU RATIO DE TRANSFERT
# ------------------------------------------------------------

# Valeurs exprimees en pourcentage d'ecart-type relatif.
# Exemple : 5 signifie un ecart-type de 5 %.

variations_ratio = [0, 0.25, 0.5, 1, 1.5, 2, 3, 5]

resultats_ratio = []

for variation in variations_ratio:

    parametres = tous_zero.copy()

    parametres["SIGMA_RATIO_REL"] = variation / 100

    simulations = lancer_simulations(
        params=parametres,
        nombre=N
    )

    resume = calculer_resume(simulations)

    resultats_ratio.append({
        "Variation du ratio (%)": variation,
        **resume,
    })


table_ratio = pd.DataFrame(resultats_ratio)

table_ratio = table_ratio.set_index(
    "Variation du ratio (%)"
)

print("\n3. SENSIBILITE AU RATIO DE TRANSFERT")
print("------------------------------------")
print(table_ratio.round(2).to_string())

table_ratio.to_csv(
    "sensibilite_ratio.csv",
    sep=";",
    decimal=","
)


# ------------------------------------------------------------
# 6. TOUTES LES SOURCES D'ERREUR COMBINEES
# ------------------------------------------------------------

# Utilisation des parametres nominaux du modele.

combine = lancer_simulations(
    nombre=500
)

print("\n4. TOUTES LES SOURCES COMBINEES")
print("-------------------------------")

print(
    f"Erreur moyenne : "
    f"{combine['erreur_relative_moyenne_pct'].mean():.2f} %"
)

print(
    f"Pire erreur : "
    f"{combine['erreur_relative_moyenne_pct'].max():.2f} %"
)

print(
    f"Scenarios avec erreur <= 2 % : "
    f"{(combine['erreur_relative_moyenne_pct'] <= LIMITE).mean() * 100:.1f} %"
)

print(
    f"Biais moyen : "
    f"{combine['erreur_signee_W'].mean():.2f} W"
)

print(
    f"Utilisation maximale HX711 : "
    f"{combine['utilisation_HX711_pct'].max():.1f} %"
)

print(
    f"Scenarios en saturation : "
    f"{combine['sature'].mean() * 100:.1f} %"
)

combine.to_csv(
    "resultats_scenarios.csv",
    sep=";",
    decimal=","
)


# ------------------------------------------------------------
# 7. GRAPHIQUE : EFFET DES SOURCES D'ERREUR
# ------------------------------------------------------------

plt.figure(figsize=(9, 5))

table_sources["Erreur moyenne (%)"].sort_values().plot(
    kind="barh"
)

plt.axvline(
    LIMITE,
    color="red",
    linestyle="--",
    label="Objectif : 2 %"
)

plt.xlabel("Erreur relative moyenne (%)")
plt.title("Effet individuel des sources d'erreur")
plt.legend()
plt.grid(axis="x", alpha=0.3)
plt.tight_layout()

plt.savefig(
    "fig1_sources.png",
    dpi=300
)


# ------------------------------------------------------------
# 8. GRAPHIQUE : SENSIBILITE AU RATIO
# ------------------------------------------------------------

plt.figure(figsize=(8, 5))

plt.plot(
    table_ratio.index,
    table_ratio["Erreur moyenne (%)"],
    marker="o",
    label="Erreur moyenne"
)

plt.plot(
    table_ratio.index,
    table_ratio["Pire erreur (%)"],
    marker="s",
    linestyle="--",
    label="Pire erreur"
)

plt.axhline(
    LIMITE,
    color="red",
    linestyle=":",
    label="Objectif : 2 %"
)

plt.xlabel("Ecart-type de variation du ratio (%)")
plt.ylabel("Erreur relative (%)")
plt.title("Sensibilite a la variation du ratio de transfert")
plt.legend()
plt.grid(alpha=0.3)
plt.tight_layout()

plt.savefig(
    "fig2_ratio.png",
    dpi=300
)


# ------------------------------------------------------------
# 9. GRAPHIQUE : DISTRIBUTION DES ERREURS
# ------------------------------------------------------------

plt.figure(figsize=(8, 5))

plt.hist(
    combine["erreur_relative_moyenne_pct"],
    bins=25,
    edgecolor="black"
)

plt.axvline(
    LIMITE,
    color="red",
    linestyle="--",
    label="Objectif : 2 %"
)

plt.axvline(
    combine["erreur_relative_moyenne_pct"].mean(),
    color="green",
    label="Moyenne"
)

plt.xlabel("Erreur relative (%)")
plt.ylabel("Nombre de scenarios")
plt.title("Distribution des erreurs avec toutes les sources")
plt.legend()
plt.grid(axis="y", alpha=0.3)
plt.tight_layout()

plt.savefig(
    "fig3_distribution.png",
    dpi=300
)


# ------------------------------------------------------------
# 10. GRAPHIQUE : ERREUR EN FONCTION DE LA PUISSANCE
# ------------------------------------------------------------

plt.figure(figsize=(8, 5))

plt.scatter(
    combine["puissance_reference_W"],
    combine["erreur_relative_moyenne_pct"],
    alpha=0.6
)

plt.axhline(
    LIMITE,
    color="red",
    linestyle="--",
    label="Objectif : 2 %"
)

plt.xlabel("Puissance de reference (W)")
plt.ylabel("Erreur relative (%)")
plt.title("Erreur du capteur en fonction de la puissance")
plt.legend()
plt.grid(alpha=0.3)
plt.tight_layout()

plt.savefig(
    "fig4_erreur_puissance.png",
    dpi=300
)


# ------------------------------------------------------------
# 11. FIN
# ------------------------------------------------------------

plt.show()

print(
    "\nAnalyse terminee. "
    "Les tableaux CSV et les graphiques ont ete enregistres."
)

"""
Modele simplifie d'un capteur de puissance sur la manivelle gauche.

Le modele simule la puissance moyenne et les principales sources d'erreur.
Il ne reproduit pas le mouvement instantane de la manivelle.
"""
import numpy as np
# ------------------------------------------------------------
# 1. PARAMETRES DU MODELE
# ------------------------------------------------------------

PARAMS = {
       # Geometrie et materiau de la manivelle
    "L": 0.170,
    "X_JAUGE": 0.085,
    "LARGEUR": 0.034,
    "EPAISSEUR": 0.014,
    "E": 68.9e9,
    "NU": 0.33,                 # Coefficient de Poisson de l'aluminium
    "SIGMA_MEF": 40e6,
    "FORCE_MEF": 1471.0,

    # Jauges et electronique
    "GF": 2.0,
    "VEX": 3.3,
    "GAIN_HX711": 128,
    "BRUIT_V": 0.09e-6,
    "OFFSET_MAX": 1.65e-3 + 200e-6,

    # Transfert mecanique
    "RATIO_NOMINAL": 0.80,   # valeur de reference, hypothese du modele

    # Conditions d'utilisation
    "T_CAL": 20.0,          # Temperature de calibration 
    "T_MIN": 0.0,           # Temperature minimale 
    "T_MAX": 50.0,          # Temperature maximale 

    # Sources d'erreur (ecarts-types ou valeurs caracteristiques)
    "SIGMA_CADENCE_REL": 0.01,  # Incertitude relative sur la cadence
    "SIGMA_RATIO_REL": 0.05,    # incertitude relative sur le ratio
    "SIGMA_MASSE": 0.002,       # erreur relative sur la masse de calibration
    "SIGMA_LEVIER": 0.5e-3,     # erreur sur le bras de calibration (m)
    "SIGMA_TEMP_TARE": 5.0,     # ecart de temperature tare-usage (C)
    "COEF_THERMIQUE": 0.03,     # variation de sensibilite (% par degre C)
    "DERIVE_ZERO": 0.05,        # derive du zero (microdeformation par degre C)
    "SIGMA_NONLINEARITE": 0.003,
    "SIGMA_DEPLACEMENT_JAUGE": 0.2e-3,

    # Calibration
    "MASSE_CAL": 20.0,          # masse etalon (kg)
    "G": 9.81,

    # Scenarios de pedalage
    "CADENCE_MIN": 60.0,
    "CADENCE_MAX": 150.0,
    "PROB_SPRINT": 0.10,
    "FORCE_SPRINT_MIN": 1500.0,
    "FORCE_SPRINT_MAX": 2000.0,
    "CADENCE_SPRINT_MIN": 60.0,
    "CADENCE_SPRINT_MAX": 110.0,
    "FORCE_NORMAL_MIN": 50,
    "FORCE_NORMAL_MAX": 500,
}


def simuler_scenario(rng, params=None, sans_erreurs=False):
    """
    Simule un scenario de pedalage.

    rng : generateur aleatoire numpy
    params : dictionnaire permettant de modifier les parametres
    sans_erreurs : desactive les erreurs aleatoires
    """

    p = PARAMS.copy()
    if params is not None:
        p.update(params)          


# ------------------------------------------------------------
# 1. CHOISIR UNE CADENCE ET UNE FORCE MAXIMALE
# ------------------------------------------------------------

    sprint = rng.random() < p["PROB_SPRINT"]

    if sprint:

        # Conditions de sprint
        cadence = rng.uniform(
            p["CADENCE_SPRINT_MIN"],
            p["CADENCE_SPRINT_MAX"]
        )

        force_pic = rng.uniform(
            p["FORCE_SPRINT_MIN"],
            p["FORCE_SPRINT_MAX"]
        )

    else:

        # Conditions normales
        cadence = rng.uniform(
            p["CADENCE_MIN"],
            p["CADENCE_MAX"]
        )

        force_pic = rng.uniform(
            p["FORCE_NORMAL_MIN"],
            p["FORCE_NORMAL_MAX"]
        )


    # ------------------------------------------------------------
    # 2. CALCUL DE LA PUISSANCE DE REFERENCE
    # ------------------------------------------------------------

    # Couple moyen selon une force de pedalage approximativement sinusoïdale
    couple = force_pic * p["L"] / np.pi

    # Vitesse angulaire
    vitesse_angulaire = 2 * np.pi * cadence / 60

    # Puissance totale developpee par les deux jambes
    puissance = 2 * couple * vitesse_angulaire

    # 2. Calculer la deformation produite par le couple
    deformation_par_Nm = ((p["SIGMA_MEF"] / p["E"]) / p["FORCE_MEF"]/ (p["L"] - p["X_JAUGE"]))
    
    couple_reference = p["FORCE_MEF"] * (p["L"] - p["X_JAUGE"])

    # 3. Tirer les erreurs aleatoires
    if sans_erreurs:
        cadence_rel = 0.0
        variation_ratio = 0.0
        erreur_masse = 0.0
        erreur_levier = 0.0
        ecart_temperature = 0.0
        non_linearite = 0.0
        deplacement_jauge = 0.0
        bruit = 0.0
        temperature = p["T_CAL"]
    else:
        cadence_rel = rng.normal(0, p["SIGMA_CADENCE_REL"])
        variation_ratio = rng.normal(0, p["SIGMA_RATIO_REL"])
        erreur_masse = rng.normal(0, p["SIGMA_MASSE"])
        erreur_levier = rng.normal(0, p["SIGMA_LEVIER"])
        ecart_temperature = rng.normal(0, p["SIGMA_TEMP_TARE"])
        non_linearite = rng.normal(0, p["SIGMA_NONLINEARITE"])
        deplacement_jauge = rng.normal(0, p["SIGMA_DEPLACEMENT_JAUGE"])
        temperature = rng.uniform(p["T_MIN"], p["T_MAX"])
        bruit = rng.normal(0, p["BRUIT_V"])

    # 4. Simuler la calibration avec une masse connue
    moment_cal_reel = (p["MASSE_CAL"] * (1 + erreur_masse) * p["G"]* (p["L"] + erreur_levier - p["X_JAUGE"]))
    
    deformation_cal = (p["RATIO_NOMINAL"] * deformation_par_Nm * moment_cal_reel* (1 + non_linearite * moment_cal_reel / couple_reference))

    # Sensibilite equivalente du pont complet
    coefficient_pont = p["GF"] * (1 + p["NU"]) / 2

    # Conversion de la deformation en tension
    tension_cal = (p["VEX"] * coefficient_pont * deformation_cal)

    # Le firmware suppose que la masse et le bras sont nominaux.
    moment_cal_suppose = p["MASSE_CAL"] * p["G"] * p["L"]       # ne tient pas compte des erreurs 

    gain_calibration = moment_cal_suppose / tension_cal

    # 5. Simuler la mesure pendant le pedalage
    moment_mesure = (couple * (p["L"] - p["X_JAUGE"]) / p["L"]* (1 - deplacement_jauge / (p["L"] - p["X_JAUGE"])))
    
    ratio_utilisation = p["RATIO_NOMINAL"] * (1 + variation_ratio)      # calcul du ratio de transfert modifier

    deformation = (ratio_utilisation * deformation_par_Nm * moment_mesure* (1 + non_linearite * moment_mesure / couple_reference))

    # Effet de la temperature sur la sensibilite
    facteur_thermique = (1 + p["COEF_THERMIQUE"] / 100 * (temperature - p["T_CAL"]))

    deformation = deformation * facteur_thermique

    # Derive du zero entre la tare et l'utilisation
    derive_zero = p["DERIVE_ZERO"] * ecart_temperature * 1e-6

    # Signal du pont complet avec effet de Poisson
    tension_mesuree = (p["VEX"] * coefficient_pont* (deformation + derive_zero)+ bruit)

    # 6. Convertir la tension en couple, puis en puissance
    couple_estime = tension_mesuree * gain_calibration
    cadence_mesuree = cadence * (1 + cadence_rel)
    puissance_estimee = (2 * couple_estime * (2 * np.pi * cadence_mesuree / 60))

    erreur_relative = abs(puissance_estimee - puissance) / puissance * 100

    # Estimation conservative de l'utilisation de la pleine echelle.
    couple_pic = np.pi * couple

    moment_pic = (couple_pic* (p["L"] - p["X_JAUGE"])/ p["L"])
    deformation_pic = (p["RATIO_NOMINAL"]* deformation_par_Nm* moment_pic* facteur_thermique)

    tension_pic = abs(p["VEX"] * coefficient_pont * deformation_pic)
    tension_pleine_echelle = 0.5 * p["VEX"] / p["GAIN_HX711"]

    utilisation_hx711 = ((tension_pic + p["OFFSET_MAX"]) / tension_pleine_echelle * 100)

    return {
        "puissance_reference_W": puissance,
        "puissance_estimee_W": puissance_estimee,
        "erreur_signee_W": puissance_estimee - puissance,
        "erreur_relative_moyenne_pct": erreur_relative,
        "cadence_rpm": cadence,
        "force_pic_N": couple_pic / p["L"],
        "variation_ratio_pct": variation_ratio * 100,
        "temperature_C": temperature,
        "utilisation_HX711_pct": utilisation_hx711,
        "sature": utilisation_hx711 >= 100,
        "type": "sprint" if sprint else "normal",
    }

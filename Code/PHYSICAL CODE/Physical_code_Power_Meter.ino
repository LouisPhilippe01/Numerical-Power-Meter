/*
 * OpenPower : firmware du capteur de puissance sur manivelle (MEC-3900)
 *
 * Carte    : Seeed XIAO nRF52840 (paquet « Seeed nRF52 mbed-enabled Boards », bibliothèque ArduinoBLE)
 * Capteurs : pont complet de 4 jauges (350 ohms, GF = 2) -> HX711 (canal A, gain 128, 80 SPS)
 *            TMR1348 + aimant : une impulsion par tour de manivelle
 * Sortie   : service BLE standard Cycling Power (0x1818), puissance totale = 2 x jambe gauche
 *
 * Câblage supposé
 *   HX711 DOUT -> D0 | HX711 SCK -> D1 | TMR1348 OUT -> D2 | DEL -> LED_BUILTIN
 *   HX711 : broche RATE à relier à 3,3 V pour obtenir 80 SPS (la carte est souvent à 10 SPS par défaut)
 *
 * Organisation du fichier
 *   1. Noyau de calcul : aucune dépendance matérielle, testable sur PC (voir la fin du fichier)
 *   2. Couche matérielle Arduino (compilée seulement sur la carte)
 *   3. Tests sur PC (compilés seulement avec -DHOST_TEST)
 *
 * Test sur PC :
 *   g++ -std=c++17 -O1 -Wall -DHOST_TEST -x c++ capteur_puissance.ino -o test_noyau && ./test_noyau
 *
 * Chaîne : comptes HX711 -> déformation -> couple (calibré) -> intégrale du couple sur un tour
 *          -> couple moyen -> puissance = couple moyen x omega / part de la jambe gauche
 * C'est la même chaîne que simulation_capteur.py : intégration par trapèzes avec les instants réels
 * des échantillons, et intégrale interpolée à l'instant exact de l'impulsion du tour.
 */

#include <stdint.h>
#include <math.h>
#include <stdlib.h>

// ============================================================================
// 1. NOYAU DE CALCUL (indépendant du matériel)
// ============================================================================
namespace cfg {
    // Valeur théorique du classeur : GF x (S x transfert) x 2 x gain x 2^23, avec eta = 0,8 (hypothèse).
    // Elle est remplacée par une calibration réelle (commande série « c »).
    constexpr float    COMPTES_PAR_NM_THEO = 7527.0f;
    constexpr float    SIGNE               = +1.0f;      // -1 si les fils A+ et A- sont inversés
    constexpr float    PART_GAUCHE         = 0.50f;      // part de la puissance fournie par la jambe mesurée
    constexpr float    L_MANIVELLE_M       = 0.170f;     // longueur de manivelle [m] (bras de calibration)
    constexpr float    G                   = 9.81f;      // [m/s2]

    constexpr uint32_t REBOND_US           = 100000UL;   // impulsions plus rapprochées : ignorées (600 rpm)
    constexpr uint32_t T_TOUR_MIN_US       = 300000UL;   // tour valide si 30 rpm <= cadence <= 200 rpm
    constexpr uint32_t T_TOUR_MAX_US       = 2000000UL;
    constexpr uint32_t TIMEOUT_US          = 3000000UL;  // sans tour valide pendant 3 s : puissance = 0
    constexpr uint32_t DT_MAX_US           = 100000UL;   // trou maximal entre deux échantillons
    constexpr int32_t  SAUT_MAX_COMPTES    = 2000000;    // saut aberrant entre deux échantillons (~266 N.m)
    constexpr int32_t  CODE_MAX            = 8388607;    // codes saturés du HX711
    constexpr int32_t  CODE_MIN            = -8388608;
}

namespace pm {

static const double PM_PI = 3.14159265358979323846;

struct Tour {                 // résultat d'un tour de manivelle validé
    float couple_moy;         // couple moyen de la jambe mesurée sur le tour [N.m]
    float cadence;            // [rpm]
    float puissance;          // puissance totale estimée [W]
};

// Trame « Cycling Power Measurement » (0x2A63) : flags, puissance, révolutions, temps (1/1024 s)
inline int encoderMesure(uint8_t* buf, float P_W, uint16_t revs, uint16_t t1024) {
    long p = lroundf(P_W);
    if (p < 0) p = 0;
    if (p > 32767) p = 32767;
    buf[0] = 0x20; buf[1] = 0x00;                 // flags : bit 5 = données de révolution de manivelle
    buf[2] = (uint8_t)(p & 0xFF); buf[3] = (uint8_t)((p >> 8) & 0xFF);
    buf[4] = (uint8_t)(revs & 0xFF); buf[5] = (uint8_t)(revs >> 8);
    buf[6] = (uint8_t)(t1024 & 0xFF); buf[7] = (uint8_t)(t1024 >> 8);
    return 8;
}

class Mesure {
public:
    double zero_comptes   = 0.0;                          // tare [comptes]
    float  comptes_par_Nm = cfg::COMPTES_PAR_NM_THEO;     // sensibilité calibrée [comptes par N.m]

    // Couple instantané [N.m] pour un code brut du HX711
    float couple(int32_t raw) const {
        return cfg::SIGNE * (float)((double)raw - zero_comptes) / comptes_par_Nm;
    }

    void definirZero(double moyenne_comptes) { zero_comptes = moyenne_comptes; }

    // Calibration statique : une masse connue au bout du bras de longueur L (après la tare)
    bool calibrerMasse(double moyenne_comptes, float masse_kg) {
        const float C = masse_kg * cfg::G * cfg::L_MANIVELLE_M;
        const float k = cfg::SIGNE * (float)(moyenne_comptes - zero_comptes) / C;
        if (!(k > 0.5f * cfg::COMPTES_PAR_NM_THEO && k < 2.0f * cfg::COMPTES_PAR_NM_THEO)) return false;
        comptes_par_Nm = k;
        return true;
    }

    // À appeler après une tare ou une calibration : on repart d'un suivi propre
    void reinitialiser() { aEch_ = false; aRef_ = false; tourValide_ = true; nFifo_ = 0; }

    // Impulsion du TMR1348 (instant en µs, temps étendu sur 64 bits). Compte chaque impulsion physique.
    void ajouterImpulsion(uint64_t t_us) {
        if (aImp_ && (t_us - tImp_) < cfg::REBOND_US) return;
        aImp_ = true; tImp_ = t_us;
        revs_++;
        temps1024_ = (uint16_t)(((t_us * 1024ULL) / 1000000ULL) & 0xFFFF);
        if (nFifo_ < FIFO) fifo_[nFifo_++] = t_us;
    }

    // Échantillon du HX711 horodaté. Retourne true si un tour valide vient d'être terminé (résultat dans out).
    bool ajouterEchantillon(int32_t raw, uint64_t t_us, Tour& out) {
        if (raw >= cfg::CODE_MAX || raw <= cfg::CODE_MIN) {      // saturation : le tour en cours est perdu
            tourValide_ = false; sature_ = true; return false;
        }
        if (aEch_) {                                             // parasite : échantillon ignoré
            int32_t d = raw - rawPrec_;
            if (d < 0) d = -d;
            if (d > cfg::SAUT_MAX_COMPTES) return false;
        }
        const float C = couple(raw);
        if (!aEch_) {
            aEch_ = true; tPrec_ = t_us; CPrec_ = C; rawPrec_ = raw; I_ = 0.0;
            return false;
        }
        const uint64_t dt = t_us - tPrec_;
        if (dt > cfg::DT_MAX_US) tourValide_ = false;            // trou dans les mesures
        const double I_new = I_ + 0.5 * ((double)C + (double)CPrec_) * (double)dt * 1e-6;   // trapèze

        bool nouveau = false;
        while (nFifo_ > 0 && fifo_[0] <= t_us) {
            uint64_t tp = fifo_[0];
            for (int i = 1; i < nFifo_; i++) fifo_[i - 1] = fifo_[i];
            nFifo_--;
            if (tp < tPrec_) tp = tPrec_;
            const double frac = (dt > 0) ? (double)(tp - tPrec_) / (double)dt : 0.0;
            const double Ip = I_ + (I_new - I_) * frac;          // intégrale à l'instant exact de l'impulsion
            if (traiterImpulsion(tp, Ip, out)) nouveau = true;
        }
        I_ = I_new; tPrec_ = t_us; CPrec_ = C; rawPrec_ = raw;
        return nouveau;
    }

    // Puissance courante : 0 si aucun tour valide depuis TIMEOUT_US
    float puissance(uint64_t now_us) const {
        return (aDernier_ && (now_us - tDernier_) <= cfg::TIMEOUT_US) ? dernier_.puissance : 0.0f;
    }
    float cadence(uint64_t now_us) const {
        return (aDernier_ && (now_us - tDernier_) <= cfg::TIMEOUT_US) ? dernier_.cadence : 0.0f;
    }
    uint16_t revs() const { return revs_; }
    uint16_t temps1024() const { return temps1024_; }
    bool sature() const { return sature_; }

private:
    static const int FIFO = 4;
    uint64_t fifo_[FIFO];
    int      nFifo_ = 0;

    bool     aEch_ = false;
    uint64_t tPrec_ = 0;
    float    CPrec_ = 0.0f;
    int32_t  rawPrec_ = 0;
    double   I_ = 0.0;                 // intégrale cumulée du couple [N.m.s]

    bool     aRef_ = false;            // impulsion de référence (début du tour en cours)
    uint64_t tRef_ = 0;
    double   IRef_ = 0.0;
    bool     tourValide_ = true;
    bool     sature_ = false;

    bool     aImp_ = false;
    uint64_t tImp_ = 0;
    uint16_t revs_ = 0;
    uint16_t temps1024_ = 0;

    bool     aDernier_ = false;
    Tour     dernier_ = {0.0f, 0.0f, 0.0f};
    uint64_t tDernier_ = 0;

    bool traiterImpulsion(uint64_t tp, double Ip, Tour& out) {
        bool ok = false;
        if (aRef_) {
            const uint64_t T = tp - tRef_;
            if (tourValide_ && T >= cfg::T_TOUR_MIN_US && T <= cfg::T_TOUR_MAX_US) {
                const double Ts = (double)T * 1e-6;
                double Cmoy = (Ip - IRef_) / Ts;                 // couple moyen sur le tour
                if (Cmoy < 0.0) Cmoy = 0.0;
                out.couple_moy = (float)Cmoy;
                out.cadence    = (float)(60.0 / Ts);
                out.puissance  = (float)(Cmoy * (2.0 * PM_PI / Ts) / cfg::PART_GAUCHE);
                dernier_ = out; tDernier_ = tp; aDernier_ = true; sature_ = false;
                ok = true;
            }
        }
        aRef_ = true; tRef_ = tp; IRef_ = Ip; tourValide_ = true;
        return ok;
    }
};

}  // namespace pm


// ============================================================================
// 2. COUCHE MATÉRIELLE ARDUINO (XIAO nRF52840)
// ============================================================================
#ifdef ARDUINO

#include <Arduino.h>
#include <ArduinoBLE.h>

const int  HX_DOUT = D0;
const int  HX_SCK  = D1;
const int  TMR_PIN = D2;
const int  LED_PIN = LED_BUILTIN;
const bool LED_ACTIF_BAS = true;          // DEL de la carte XIAO : allumée à l'état bas

const int  N_MOY       = 400;             // échantillons moyennés pour la tare et la calibration (5 s à 80 SPS)
const int  N_IGNORER   = 10;              // premiers échantillons ignorés (stabilisation du HX711)
const uint32_t DELAI_MODE_MS = 15000;     // délai maximal d'une tare ou d'une calibration

pm::Mesure mesure;

// ---- Interruptions : on ne fait qu'horodater ----------------------------------------------
volatile uint32_t g_drdy_us = 0;
volatile bool     g_drdy = false;
volatile uint32_t g_imp_us = 0;
volatile uint32_t g_imp_prec_us = 0;
volatile bool     g_imp = false;

void isrDrdy() { g_drdy_us = micros(); g_drdy = true; }

void isrAimant() {
    uint32_t now = micros();
    if (g_imp_prec_us != 0 && (now - g_imp_prec_us) < cfg::REBOND_US) return;   // rebond
    g_imp_prec_us = now;
    g_imp_us = now;
    g_imp = true;
}

// ---- Temps sur 64 bits (micros() déborde toutes les 71 minutes) -----------------------------
uint64_t micros64() {
    static uint32_t hi = 0, last = 0;
    uint32_t now = micros();
    if (now < last) hi++;
    last = now;
    return ((uint64_t)hi << 32) | now;
}

uint64_t etendre(uint32_t t32, uint64_t now64) {
    uint64_t t = (now64 & ~0xFFFFFFFFULL) | t32;
    if (t > now64) t -= (1ULL << 32);
    return t;
}

// ---- HX711 ---------------------------------------------------------------------------------
bool lireHX711(int32_t &out) {
    if (digitalRead(HX_DOUT) == HIGH) return false;          // conversion pas terminée
    uint32_t v = 0;
    noInterrupts();                                          // SCK haut > 60 µs mettrait le HX711 en veille
    for (int i = 0; i < 24; i++) {
        digitalWrite(HX_SCK, HIGH);
        delayMicroseconds(1);
        v = (v << 1) | (uint32_t)digitalRead(HX_DOUT);
        digitalWrite(HX_SCK, LOW);
        delayMicroseconds(1);
    }
    digitalWrite(HX_SCK, HIGH);                              // 25e impulsion : canal A, gain 128
    delayMicroseconds(1);
    digitalWrite(HX_SCK, LOW);
    interrupts();
    if (v & 0x800000UL) v |= 0xFF000000UL;
    out = (int32_t)v;
    return true;
}

// ---- Tare et calibration (non bloquantes) ------------------------------------------------
enum Mode { MODE_NORMAL, MODE_TARE, MODE_CAL };
Mode     mode = MODE_NORMAL;
double   accSomme = 0.0;
int      accN = 0, accIgnorer = 0;
float    masseCal = 0.0f;
uint32_t modeDebutMs = 0;

bool     erreurHX = false;
uint32_t dernierEchMs = 0;
uint64_t dernierEnvoiUs = 0;

void demarrerMode(Mode m, float masse_kg) {
    mode = m; masseCal = masse_kg;
    accSomme = 0.0; accN = 0; accIgnorer = N_IGNORER;
    modeDebutMs = millis();
    if (m == MODE_TARE) Serial.println("Tare en cours : manivelle non chargee...");
    if (m == MODE_CAL)  Serial.println("Calibration en cours : masse suspendue au bout du bras...");
}

void finaliserMode() {
    const double moyenne = accSomme / accN;
    if (mode == MODE_TARE) {
        mesure.definirZero(moyenne);
        Serial.print("Tare terminee : zero = ");
        Serial.println((float)moyenne);
    } else if (mode == MODE_CAL) {
        if (mesure.calibrerMasse(moyenne, masseCal)) {
            Serial.print("Calibration terminee : COMPTES_PAR_NM = ");
            Serial.println(mesure.comptes_par_Nm);
            Serial.println("(a reporter dans cfg::COMPTES_PAR_NM_THEO pour la conserver apres un redemarrage)");
        } else {
            Serial.println("Calibration refusee : valeur hors de la plage plausible (tare faite ? signe du pont ?)");
        }
    }
    mode = MODE_NORMAL;
    mesure.reinitialiser();
}

// ---- BLE : service Cycling Power ---------------------------------------------------------------
BLEService        cyclingPowerService("1818");
BLECharacteristic powerMeasurement("2A63", BLERead | BLENotify, 8);
BLECharacteristic powerFeature("2A65", BLERead, 4);
BLECharacteristic sensorLocation("2A5D", BLERead, 1);

void onConnecte(BLEDevice central)    { Serial.println("BLE : connecte"); }
void onDeconnecte(BLEDevice central)  { Serial.println("BLE : deconnecte"); BLE.advertise(); }

void envoyerBLE(float P_W, uint64_t now_us) {
    dernierEnvoiUs = now_us;
    if (!BLE.connected()) return;
    uint8_t buf[8];
    int n = pm::encoderMesure(buf, P_W, mesure.revs(), mesure.temps1024());
    powerMeasurement.writeValue(buf, n);
}

// ---- DEL d'état -----------------------------------------------------------------------------
void ledEcrire(bool allumee) { digitalWrite(LED_PIN, (allumee ^ LED_ACTIF_BAS) ? HIGH : LOW); }

void majLed(uint32_t ms) {
    if (mode != MODE_NORMAL) { ledEcrire(true); return; }                    // tare ou calibration : fixe
    if (erreurHX || mesure.sature()) { ledEcrire((ms / 100) % 2 == 0); return; }   // défaut : clignote vite
    uint32_t periode = BLE.connected() ? 3000 : 1000;
    ledEcrire((ms % periode) < 100);                                         // éclair bref
}

// ---- Commandes série : t | c <kg> | k | r ------------------------------------------------------
void executer(const char* s) {
    if (s[0] == 't') {
        demarrerMode(MODE_TARE, 0.0f);
    } else if (s[0] == 'c') {
        float m = (float)atof(s + 1);
        if (m > 0.5f && m < 100.0f) demarrerMode(MODE_CAL, m);
        else Serial.println("Masse invalide (0,5 a 100 kg). Exemple : c 10");
    } else if (s[0] == 'k') {
        Serial.print("zero = "); Serial.print((float)mesure.zero_comptes);
        Serial.print(" | comptes par N.m = "); Serial.println(mesure.comptes_par_Nm);
    } else if (s[0] == 'r') {
        mesure.comptes_par_Nm = cfg::COMPTES_PAR_NM_THEO;
        Serial.println("Sensibilite theorique rechargee.");
    } else {
        Serial.println("Commandes : t (tare) | c <kg> (calibration) | k (valeurs) | r (valeur theorique)");
    }
}

void commandeSerie() {
    static char ligne[24];
    static uint8_t n = 0;
    while (Serial.available()) {
        char c = (char)Serial.read();
        if (c == '\n' || c == '\r') {
            if (n > 0) { ligne[n] = 0; executer(ligne); n = 0; }
        } else if (n < sizeof(ligne) - 1) {
            ligne[n++] = c;
        }
    }
}

// ---- Traitement d'un échantillon ----------------------------------------------------------------
void traiterEchantillon(int32_t raw, uint64_t t_us, uint64_t now_us) {
    dernierEchMs = millis();
    erreurHX = false;
    if (mode != MODE_NORMAL) {
        if (accIgnorer > 0) { accIgnorer--; return; }
        accSomme += (double)raw;
        if (++accN >= N_MOY) finaliserMode();
        return;
    }
    pm::Tour t;
    if (mesure.ajouterEchantillon(raw, t_us, t)) {
        envoyerBLE(t.puissance, now_us);
        Serial.print("Couple moyen : ");   Serial.print(t.couple_moy);
        Serial.print(" N.m | Cadence : ");  Serial.print(t.cadence);
        Serial.print(" rpm | Puissance : "); Serial.print(t.puissance);
        Serial.println(" W");
    }
}

// ---- Initialisation ------------------------------------------------------------------------------
void setup() {
    Serial.begin(115200);                                    // on n'attend pas l'ordinateur : capteur autonome

    pinMode(LED_PIN, OUTPUT);
    ledEcrire(false);
    pinMode(HX_DOUT, INPUT);
    pinMode(HX_SCK, OUTPUT);
    digitalWrite(HX_SCK, LOW);
    pinMode(TMR_PIN, INPUT_PULLUP);

    attachInterrupt(digitalPinToInterrupt(HX_DOUT), isrDrdy, FALLING);
    attachInterrupt(digitalPinToInterrupt(TMR_PIN), isrAimant, FALLING);   // vérifier le front dans la fiche du TMR1348

    if (!BLE.begin()) {
        Serial.println("Erreur Bluetooth !");
        while (true) { ledEcrire(true); delay(100); ledEcrire(false); delay(100); }
    }
    BLE.setLocalName("OpenPower");
    BLE.setAppearance(0x0484);                               // capteur de puissance cycliste
    BLE.setAdvertisedService(cyclingPowerService);

    cyclingPowerService.addCharacteristic(powerMeasurement);
    cyclingPowerService.addCharacteristic(powerFeature);
    cyclingPowerService.addCharacteristic(sensorLocation);
    BLE.addService(cyclingPowerService);

    uint32_t feat = 0x00000008;                              // bit 3 : données de révolution de manivelle
    powerFeature.writeValue((uint8_t*)&feat, 4);
    uint8_t loc = 5;                                         // 5 = manivelle gauche
    sensorLocation.writeValue(&loc, 1);

    BLE.setEventHandler(BLEConnected, onConnecte);
    BLE.setEventHandler(BLEDisconnected, onDeconnecte);
    BLE.advertise();

    dernierEchMs = millis();
    Serial.println("Capteur OpenPower initialise.");
    Serial.println("Commandes : t | c <kg> | k | r");
    demarrerMode(MODE_TARE, 0.0f);                           // tare automatique au démarrage
}

// ---- Boucle principale ----------------------------------------------------------------------------
void loop() {
    BLE.poll();
    const uint64_t now = micros64();

    if (g_imp) {
        noInterrupts(); uint32_t t32 = g_imp_us; g_imp = false; interrupts();
        mesure.ajouterImpulsion(etendre(t32, now));
    }

    if (g_drdy) {
        noInterrupts(); uint32_t t32 = g_drdy_us; g_drdy = false; interrupts();
        int32_t raw;
        if (lireHX711(raw)) traiterEchantillon(raw, etendre(t32, now), now);
    }

    // Arrêt du pédalage : on continue d'envoyer une puissance nulle (au moins une trame toutes les 1,2 s)
    if (now - dernierEnvoiUs >= 1200000ULL) envoyerBLE(mesure.puissance(now), now);

    const uint32_t ms = millis();
    if (mode != MODE_NORMAL && ms - modeDebutMs > DELAI_MODE_MS) {
        Serial.println("Delai depasse : HX711 non detecte ? (cables, alimentation, RATE)");
        mode = MODE_NORMAL; erreurHX = true; mesure.reinitialiser();
    }
    if (mode == MODE_NORMAL && ms - dernierEchMs > 1000) erreurHX = true;

    commandeSerie();
    majLed(ms);
}

#endif  // ARDUINO


// ============================================================================
// 3. TESTS SUR PC (compilés avec -DHOST_TEST)
// ============================================================================
#ifdef HOST_TEST

#include <stdio.h>
#include <random>
#include <vector>

static int echecs = 0;
static void verifier(bool ok, const char* nom) {
    printf("  [%s] %s\n", ok ? "OK" : "ÉCHEC", nom);
    if (!ok) echecs++;
}

// Simule un pédalage à cadence constante. Le signal de test est un lobe sin^2 sur une demi-révolution
// d'amplitude arbitraire : l'algorithme intègre le signal, donc sa précision ne dépend pas de la forme.
struct Options {
    double rpm = 60.0, duree_s = 20.0, bruit_comptes = 0.0, phase_imp = 0.37;
    double zero = 12345.0;
    int    echantillon_sature = -1;          // indice d'un échantillon à saturer (-1 = aucun)
    double pause_debut_s = -1.0, pause_fin_s = -1.0;   // pas de pédalage ni d'impulsions pendant la pause
};

struct Bilan { int nb = 0, nb_attendu_hors_pause = 0; double err_max = 0, err_rms = 0, zero_pause = -1; bool repris = false; };

static Bilan simuler(const Options& o, unsigned seed) {
    const double fs = 80.0, T = 60.0 / o.rpm, A = 100.0, K = cfg::COMPTES_PAR_NM_THEO;
    const double P_vraie = (A / 4.0) * (2.0 * pm::PM_PI / T) / cfg::PART_GAUCHE;   // moyenne sin^2 sur demi-tour = A/4
    const uint64_t t0_us = 5000000ULL;                                               // départ non nul
    std::mt19937 gen(seed);
    std::normal_distribution<double> bruit(0.0, o.bruit_comptes > 0 ? o.bruit_comptes : 1.0);

    pm::Mesure m;
    m.definirZero(o.zero);
    Bilan b;
    double somme2 = 0;
    long n_imp = 0;
    const int N = (int)(o.duree_s * fs);
    double t_prochaine_imp = o.phase_imp * T;
    for (int k = 0; k < N; k++) {
        const double ts = k / fs;
        const bool pause = (o.pause_debut_s >= 0 && ts >= o.pause_debut_s && ts < o.pause_fin_s);
        while (t_prochaine_imp <= ts) {                                   // impulsions arrivées avant cet échantillon
            if (!(o.pause_debut_s >= 0 && t_prochaine_imp >= o.pause_debut_s && t_prochaine_imp < o.pause_fin_s))
                m.ajouterImpulsion(t0_us + (uint64_t)llround(t_prochaine_imp * 1e6)), n_imp++;
            t_prochaine_imp += T;
        }
        const double ph = fmod(ts, T) / T;
        double C = (!pause && ph < 0.5) ? A * pow(sin(2.0 * pm::PM_PI * ph), 2.0) : 0.0;
        double raw_d = C * K + o.zero + (o.bruit_comptes > 0 ? bruit(gen) : 0.0);
        int32_t raw = (int32_t)llround(raw_d);
        if (k == o.echantillon_sature) raw = cfg::CODE_MAX;
        const uint64_t t_us = t0_us + (uint64_t)llround(ts * 1e6);
        pm::Tour tour;
        if (m.ajouterEchantillon(raw, t_us, tour)) {
            const double e = (tour.puissance - P_vraie) / P_vraie * 100.0;
            if (b.nb >= 1) { if (fabs(e) > b.err_max) b.err_max = fabs(e); somme2 += e * e; }
            b.nb++;
            if (o.pause_fin_s >= 0 && ts > o.pause_fin_s) b.repris = true;
        }
        if (pause && ts > o.pause_debut_s + 4.0 && b.zero_pause < 0) b.zero_pause = m.puissance(t_us);
    }
    b.err_rms = (b.nb > 1) ? sqrt(somme2 / (b.nb - 1)) : 0.0;
    return b;
}

int main() {
    printf("=== Tests du noyau de calcul ===\n\n");

    printf("1. Sans bruit, décalage de zéro 12345 comptes, impulsion à une phase quelconque\n");
    for (double rpm : {40.0, 60.0, 90.0, 120.0}) {
        Options o; o.rpm = rpm;
        Bilan b = simuler(o, 1);
        printf("   %5.0f rpm : %2d tours, erreur max %.4f %%\n", rpm, b.nb, b.err_max);
        verifier(b.nb >= 8 && b.err_max < 0.1, "erreur de puissance < 0,1 %");
    }

    printf("\n2. Avec bruit de 1 µV (≈ 651 comptes) par échantillon\n");
    {
        Options o; o.rpm = 60; o.bruit_comptes = 651.0; o.duree_s = 60.0;
        Bilan b = simuler(o, 7);
        printf("   %d tours, erreur rms %.3f %%, max %.3f %%\n", b.nb, b.err_rms, b.err_max);
        verifier(b.err_max < 0.5, "erreur de puissance < 0,5 % avec le bruit");
    }

    printf("\n3. Pause de 6 s puis reprise (le capteur doit se relancer tout seul)\n");
    {
        Options o; o.rpm = 60; o.duree_s = 30; o.pause_debut_s = 10; o.pause_fin_s = 16;
        Bilan b = simuler(o, 1);
        printf("   puissance pendant la pause : %.1f W ; reprise : %s\n", b.zero_pause, b.repris ? "oui" : "non");
        verifier(b.zero_pause == 0.0, "puissance = 0 pendant la pause");
        verifier(b.repris, "mesure reprise après la pause");
    }

    printf("\n4. Échantillon saturé : le tour concerné est écarté\n");
    {
        Options o; o.rpm = 60; o.duree_s = 20;
        Bilan b0 = simuler(o, 1);
        o.echantillon_sature = 7 * 80 + 20;
        Bilan b1 = simuler(o, 1);
        printf("   tours validés : %d sans saturation, %d avec\n", b0.nb, b1.nb);
        verifier(b1.nb == b0.nb - 1, "exactement un tour écarté");
    }

    printf("\n5. Calibration par masse connue (sensibilité réelle 1 %% au-dessus de la valeur théorique)\n");
    {
        pm::Mesure m;
        const double k_vrai = cfg::COMPTES_PAR_NM_THEO * 1.01;
        const double zero = -4321.0;
        m.definirZero(zero);
        const double C = 10.0 * cfg::G * cfg::L_MANIVELLE_M;
        bool ok = m.calibrerMasse(zero + C * k_vrai, 10.0f);
        printf("   sensibilité retrouvée : %.1f (vraie : %.1f)\n", m.comptes_par_Nm, k_vrai);
        verifier(ok && fabs(m.comptes_par_Nm - k_vrai) / k_vrai < 1e-4, "calibration retrouve la sensibilité à 0,01 %");
        pm::Mesure m2; m2.definirZero(0.0);
        verifier(!m2.calibrerMasse(10.0, 10.0f), "calibration refusée si le signal est absurde");
    }

    printf("\n6. Trame BLE\n");
    {
        uint8_t buf[8];
        int n = pm::encoderMesure(buf, 314.4f, 5, 1000);
        verifier(n == 8 && buf[0] == 0x20 && buf[1] == 0x00 && buf[2] == 0x3A && buf[3] == 0x01 &&
                 buf[4] == 5 && buf[5] == 0 && buf[6] == 0xE8 && buf[7] == 0x03, "octets : flags 0x0020, 314 W, 5 tours, t = 1000");
        pm::encoderMesure(buf, -12.0f, 0, 0);
        verifier(buf[2] == 0 && buf[3] == 0, "puissance négative ramenée à 0 W");
    }

    printf("\n%s\n", echecs == 0 ? "TOUS LES TESTS PASSENT" : "DES TESTS ÉCHOUENT");
    return echecs == 0 ? 0 : 1;
}

#endif  // HOST_TEST

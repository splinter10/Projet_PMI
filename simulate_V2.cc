#include <Arduino.h>
#include <Wire.h>
#include <U8g2lib.h>
#include <cstdio>

enum Mode : uint8_t { MANUEL, AUTO, DIAGNOSTIC };
enum TypeCapteur : uint8_t { IR, LASER };
enum Action : uint8_t { AUCUNE_ACTION = 0, V1 = 1, V2 = 2, V3 = 4 };

// ============================================================
// B-ORIENT - CONFIGURATION UTILISATEUR
// Modifier les valeurs ci-dessous, puis recompiler et televerser.
// Toutes les durees sont en millisecondes (ms).
// Version simplifiee : aucun controle temporel des verins.
// Les stations S1, S2 et S3 peuvent etre occupees par le meme colis.
// Le diagnostic de blocage informe sans commander les relais.
// ============================================================

// 1. GENERAL : true = activer ; false = desactiver.
constexpr bool ACTIVER_VERINS = true; // false : simulation, relais physiques OFF
constexpr bool FILTRER_CAPTEURS = true; // false : reaction sur changement brut (risque de faux fronts)
constexpr bool ACTIVER_GARDE_QR = true; // false : supprimer uniquement la garde apres S0
constexpr bool DEBUG_SERIAL = true; // false : masquer les traces normales (defauts conserves)
constexpr bool ACTIVER_OLED = true; // false : pas d'initialisation ni de rafraichissement
constexpr Mode MODE_DEMARRAGE = MANUEL; // MANUEL, AUTO, DIAGNOSTIC
// Convoyeur vide au demarrage et a chaque changement de mode.

// 2. BROCHAGE : ne modifier que si le cablage physique change.
constexpr uint8_t PIN_S0 = 12, PIN_S1 = 13, PIN_S2 = 14, PIN_S3 = 21;
constexpr uint8_t PIN_V1 = 7, PIN_V2 = 6, PIN_V3 = 5;
constexpr uint8_t PIN_RELAIS_INUTILISE = 4; // ancien R4, maintenu OFF
constexpr uint8_t QR_GAUCHE_RX = 15, QR_GAUCHE_TX = 16;
constexpr uint8_t QR_DROITE_RX = 17, QR_DROITE_TX = 18;
constexpr uint8_t LINK_SDA = 10, LINK_SCL = 11;
constexpr uint8_t OLED_SDA = 8, OLED_SCL = 9;
constexpr uint8_t RELAIS_ACTIF = LOW; // LOW ou HIGH, selon le module relais
// Boutons B1/B2/B3 : valeurs 1, 2 ou 3 (une fois chacune).
constexpr uint8_t BOUTON_V1 = 3, BOUTON_V2 = 2, BOUTON_V3 = 1;

// 3. CAPTEURS : IR = KY-032 ; LASER = LDR + faisceau.
constexpr uint8_t DETECTION_IR = LOW; // LOW ou HIGH selon la sortie du capteur
constexpr uint8_t DETECTION_LASER = HIGH; // HIGH = faisceau coupe ; LOW si module inverse
// Ordre des capteurs : S0, S1, S2, S3. Choisir IR ou LASER pour chacun.
// Le diagnostic (page 3) utilise le profil AUTO.
constexpr TypeCapteur CAPTEURS_AUTO[4] = {LASER, LASER, LASER, LASER};

// 4. FILTRAGE : 0 = aucune attente pour le front concerne.
// Augmenter si faux fronts ; diminuer si deux colis sont confondus.
constexpr uint32_t TEMPS_DETECTION_S0 = 25, TEMPS_LIBERATION_S0 = 200;
constexpr uint32_t TEMPS_DETECTION_S1 = 25, TEMPS_LIBERATION_S1 = 200;
constexpr uint32_t TEMPS_DETECTION_S2 = 25, TEMPS_LIBERATION_S2 = 200;
constexpr uint32_t TEMPS_DETECTION_S3 = 25, TEMPS_LIBERATION_S3 = 200;

// 5. ACTIONS : AUCUNE_ACTION, V1, V2, V3 ou combinaison avec |.
// Exemples : V1 | V2, V2 | V3, V1 | V2 | V3.
// Les actions mecaniques sont appliquees au fil du passage aux stations.
constexpr uint8_t ACTION_QR_GAUCHE = V1;
constexpr uint8_t ACTION_QR_DROITE = V3;
constexpr uint8_t ACTION_QR_AVANT = AUCUNE_ACTION;
constexpr uint8_t ACTION_QR_ARRIERE = V1 | V2;
constexpr uint8_t ACTION_QR_INCONNU = AUCUNE_ACTION; // recommande : ne pas tourner sans QR valide

// 6. QR : true = prendre en compte la lecture ; false = ignorer cette face.
// Les lecteurs distants continuent de fonctionner sur l'esclave (protocole inchange).
constexpr bool ACTIVER_QR_GAUCHE = true;
constexpr bool ACTIVER_QR_DROITE = true;
constexpr bool ACTIVER_QR_AVANT = true;
constexpr bool ACTIVER_QR_ARRIERE = true;
constexpr uint32_t QR_BAUDRATE = 9600; // doit correspondre aux lecteurs locaux
constexpr uint32_t QR_FIN_TRAME = 80; // fin de lecture en l'absence de terminateur
constexpr uint32_t QR_GARDE_APRES_COLIS = 150; // garde apres liberation filtree de S0
constexpr uint32_t QR_TIMEOUT = 8000; // duree maximale d'une session QR
constexpr unsigned QR_OCTETS_PAR_BOUCLE = 256; // budget UART par tour (>=1)

// 7. COMMUNICATION MAITRE-ESCLAVE : conserver le protocole V2.
constexpr uint32_t I2C_FREQUENCE = 100000; // Hz, doit convenir aux deux cartes
constexpr uint32_t I2C_INTERVALLE = 30; // periode d'interrogation
constexpr uint32_t I2C_TIMEOUT_SESSION = 300; // accusé de reception de session
constexpr uint16_t I2C_TIMEOUT_BUS = 30; // timeout d'une transaction
constexpr uint32_t SERIAL_BAUDRATE = 115200; // moniteur serie

// 8. MULTICOLIS ET DIAGNOSTIC
constexpr uint8_t MAX_COLIS = 16; // 1 a 255, nombre de colis suivis
constexpr uint32_t ALERTE_COLIS_BLOQUE = 10000; // 0 = alerte OFF ; sinon message serie unique, sans arret

// 9. OLED SH1107 128x128
constexpr uint32_t OLED_FREQUENCE_I2C = 400000; // Hz
constexpr uint32_t OLED_RAFRAICHISSEMENT = 80; // intervalle minimal entre envois
constexpr uint8_t OLED_LIGNES = 4; // 1 a 4 (place disponible sur l'ecran)

// ============================================================
// PROGRAMME PRINCIPAL - NE PAS MODIFIER POUR UN SIMPLE REGLAGE
// ============================================================

constexpr uint8_t SLAVE_ADDR = 0x42;
constexpr uint8_t SIGNATURE = 0xA5, VERSION = 2, CMD_SESSION = 0xC1;
constexpr uint8_t PACKET_SIZE = 12;
constexpr uint8_t BROCHES_CAPTEURS[4] = {PIN_S0, PIN_S1, PIN_S2, PIN_S3};
constexpr uint8_t BROCHES_RELAIS[3] = {PIN_V1, PIN_V2, PIN_V3};
constexpr uint8_t RELAIS_ON = RELAIS_ACTIF, RELAIS_OFF = RELAIS_ACTIF == LOW ? HIGH: LOW;
constexpr uint32_t DELAIS_DETECTION[4] = {TEMPS_DETECTION_S0, TEMPS_DETECTION_S1, TEMPS_DETECTION_S2, TEMPS_DETECTION_S3};
constexpr uint32_t DELAIS_LIBERATION[4] = {TEMPS_LIBERATION_S0, TEMPS_LIBERATION_S1, TEMPS_LIBERATION_S2, TEMPS_LIBERATION_S3};
constexpr uint8_t BITS_BOUTONS_MANUELS[3] = {BOUTON_V1 - 1, BOUTON_V2 - 1, BOUTON_V3 - 1};
constexpr uint8_t MASQUE_QR_ACTIFS = (ACTIVER_QR_GAUCHE ? 1:0)|(ACTIVER_QR_DROITE ? 2:0)|(ACTIVER_QR_AVANT ? 4:0)|(ACTIVER_QR_ARRIERE ? 8:0);
constexpr uint32_t GARDE_QR_MS = ACTIVER_GARDE_QR ? QR_GARDE_APRES_COLIS: 0;
static_assert(MAX_COLIS > 0, "MAX_COLIS doit etre positif");
static_assert(OLED_LIGNES >= 1 && OLED_LIGNES <= 4, "OLED_LIGNES : 1 a 4");
static_assert(BOUTON_V1 >= 1 && BOUTON_V1 <= 3 && BOUTON_V2 >= 1 && BOUTON_V2 <= 3 && BOUTON_V3 >= 1 && BOUTON_V3 <= 3, "Boutons : 1 a 3");
static_assert(BOUTON_V1 != BOUTON_V2 && BOUTON_V1 != BOUTON_V3 && BOUTON_V2 != BOUTON_V3, "Boutons distincts");
static_assert((ACTION_QR_GAUCHE | ACTION_QR_DROITE | ACTION_QR_AVANT | ACTION_QR_ARRIERE | ACTION_QR_INCONNU) <= 7, "Action QR invalide");
static_assert(QR_OCTETS_PAR_BOUCLE > 0 && I2C_INTERVALLE > 0 && I2C_TIMEOUT_SESSION > 0 && QR_TIMEOUT > 0, "Temporisation ou budget invalide");

// Structures et variables du programme
enum Face : uint8_t { AUCUNE = 0, GAUCHE = 1, DROITE = 2, AVANT = 3, ARRIERE = 4 };
struct EtatLecteurQR {
    bool lectureEnCours = false;
    uint32_t dernierOctetMs = 0;
};

HardwareSerial uartGauche(1), uartDroite(2);
U8G2_SH1107_PIMORONI_128X128_F_HW_I2C oled(U8G2_R0, U8X8_PIN_NONE, OLED_SCL, OLED_SDA);
EtatLecteurQR etatQRGauche, etatQRDroite;

// Les masques contiennent un bit par face (4 bits) ou par station (3 bits).
// Une station est d'abord atteinte, puis liberee. Ces deux etats sont independants.
struct Colis {
    uint32_t id = 0;
    uint8_t facesQR = 0;
    uint8_t actions = 0;
    uint8_t stationsAtteintes = 0;
    uint8_t stationsLiberees = 0;
    bool lectureTerminee = false;
    bool prisEnCharge = false;
};
Colis fileColis[MAX_COLIS];
uint8_t nombreColis = 0;
uint32_t dernierIdColis = 0, colisTraites = 0;
uint32_t idColisEnLecture = 0, debutLectureMs = 0, liberationS0Ms = 0;
bool s0Libere = false;

struct Capteur {
    bool presenceBrute = false;
    bool presence = false;
    bool frontMontant = false;
    bool frontDescendant = false;
    uint32_t dernierChangementMs = 0;
};
Capteur capteurs[4];
struct Station {
    uint32_t id = 0, arriveeMs = 0;
    bool occupee = false, alerteEnvoyee = false;
};
Station stations[3];
bool etatVerins[3] = {false, false, false}; // commande demandee, PAS retour physique

Mode mode = MODE_DEMARRAGE;
bool modeAutomatique() {
    return mode == AUTO;
}
const char *defaut = nullptr;
Face derniereFaceQR = AUCUNE;
bool ecranAMettreAJour = true; // Redessiner seulement si une information a change.
uint32_t dernierAffichageMs = 0;
bool communicationOK = false, communicationEtablie = false, busInitialise = false;
uint8_t boutons = 0;
// B4 : un seul changement de mode par appui. Les boutons manuels
// deja maintenus au changement de mode doivent etre relaches puis reappuyes.
uint8_t boutonsBloques = 7;
bool b4Disponible = false;
uint32_t derniereInterrogationMs = 0;
uint32_t sessionDemandee = 0, sessionRecue = 0, envoiSessionMs = 0, dernierPaquetMs = 0;
bool attenteSession = true, esclaveOccupe = false;
uint16_t compteurQREsclave = 0;

// ------------------------------------------------------------
// Fonctions communes : QR, paquets I2C et file de colis
// ------------------------------------------------------------
inline uint8_t masqueFace(uint8_t f) {
    return f >= 1 && f <= 4 ? uint8_t(1u<<(f - 1)) : 0;
}

inline uint32_t lireUint32(const uint8_t *paquet) {
    return uint32_t(paquet[0]) | (uint32_t(paquet[1])<<8) | (uint32_t(paquet[2])<<16) | (uint32_t(paquet[3])<<24);
}

inline void ecrireUint32(uint8_t *paquet, uint32_t valeur) {
    for (uint8_t i = 0; i < 4; i++) paquet[i] = uint8_t(valeur>>(8*i));
}
// Deux colis successifs peuvent avoir leur QR sur la meme face.
// On termine les trames UART sans imposer de delai entre leurs lectures.
inline void viderLecteurQR(HardwareSerial &uart, EtatLecteurQR &etat) {
    etat = EtatLecteurQR{};
    int nombreOctets = uart.available();
    while (nombreOctets-->0) uart.read();
}

template < class Traitement>
void lireLecteurQR(HardwareSerial &uart, EtatLecteurQR &etat, Face face, Traitement traitement) {
    // Budget par boucle : ne pas monopoliser le processeur.
    for (unsigned i = 0; i < QR_OCTETS_PAR_BOUCLE && uart.available()>0; i++) {
        int valeur = uart.read();
        if (valeur < 0) break;
        uint8_t octet = uint8_t(valeur);
        if (octet == '\r' || octet == '\n' || octet == 0x03) {
            if (etat.lectureEnCours) {
                etat.lectureEnCours = false;
                traitement(face);
            }
        } else if (octet == 0x02) etat.lectureEnCours = false;
        else if (octet >= 0x20 && octet != 0x7F) {
            etat.lectureEnCours = true;
            etat.dernierOctetMs = millis();
        }
    }
    if (etat.lectureEnCours && uart.available() == 0 && millis()-etat.dernierOctetMs >= QR_FIN_TRAME) {
        etat.lectureEnCours = false;
        traitement(face);
    }
}

const char* nomFaceQR(uint8_t masque) {
    switch (masque) {
        case 1: return "GCH";
        case 2: return "DRT";
        case 4: return "AVT";
        case 8: return "ARR";
        case 0: return "INC";
        default: return "AMB";
    }
}
const char* nomAction(uint8_t action) {
    switch (action) {
        case 1: return "V1";
        case 2: return "V2";
        case 3: return "V1 -> V2";
        case 4: return "V3";
        case 5: return "V1+V3";
        case 6: return "V2+V3";
        case 7: return "V1+V2+V3";
        default: return "---";
    }
}

uint8_t actionsSelonFace(uint8_t facesQR) {
    switch (facesQR) {
        case 1: return ACTION_QR_GAUCHE;
        case 2: return ACTION_QR_DROITE;
        case 4: return ACTION_QR_AVANT;
        case 8: return ACTION_QR_ARRIERE;
        case 0: return ACTION_QR_INCONNU;
        default: return AUCUNE_ACTION;
    }
}

bool qrAmbigu(uint8_t masque) {
    return masque && (masque & (masque - 1));
}
Colis* trouverColis(uint32_t id) {
    for (uint8_t i = 0; i < nombreColis; i++) {
        if (fileColis[i].id == id) {
            return &fileColis[i];
        }
    }
    return nullptr;
}
Colis* prochainColisStation(uint8_t indiceStation) {
    for (uint8_t i = 0; i < nombreColis; i++) {
        if (!(fileColis[i].stationsLiberees & (1u << indiceStation))) {
            return &fileColis[i];
        }
    }
    return nullptr;
}

// ------------------------------------------------------------
// Commande des verins et gestion des defauts
// ------------------------------------------------------------
void commanderVerin(uint8_t i, bool activer) {
    // Si la commande ne change pas, ne pas commuter le relais.
    if (etatVerins[i] == activer) return;
    etatVerins[i] = activer;
    digitalWrite(BROCHES_RELAIS[i], ACTIVER_VERINS && activer ? RELAIS_ON : RELAIS_OFF);
    if (DEBUG_SERIAL) Serial.printf("[%s] V%u %s\n", ACTIVER_VERINS ? "RELAIS": "SIMU", i + 1, activer ? "ON": "OFF");
    ecranAMettreAJour = true;
}

void couperVerins() {
    for (uint8_t i = 0; i < 3; i++) commanderVerin(i, false);
}

void signalerDefaut(const char* message) {
    if (defaut) return;
    defaut = message;
    couperVerins();
    boutonsBloques = 7;
    ecranAMettreAJour = true;
    Serial.printf("[DEFAUT] %s ; commandes OFF (pas un arret de securite)\n", message);
}

// ------------------------------------------------------------
// Lecture et filtrage des capteurs
// ------------------------------------------------------------
uint8_t niveauPresence(uint8_t i) {
    TypeCapteur type = CAPTEURS_AUTO[i];
    return type == IR ? DETECTION_IR: DETECTION_LASER;
}

bool lirePresence(uint8_t i) {
    return digitalRead(BROCHES_CAPTEURS[i]) == niveauPresence(i);
}

void lireCapteurs() {
    uint32_t maintenant = millis();
    for (uint8_t i = 0; i < 4; i++) {
        auto &capteur = capteurs[i];
        capteur.frontMontant = capteur.frontDescendant = false;
        bool presenceBrute = lirePresence(i); // logique interne : true/HIGH = presence
        if (presenceBrute != capteur.presenceBrute) {
            capteur.presenceBrute = presenceBrute;
            capteur.dernierChangementMs = maintenant;
            if (mode == DIAGNOSTIC) ecranAMettreAJour = true;
        }
        // Les deux fronts peuvent avoir des durees de filtrage differentes.
        uint32_t delai = presenceBrute ? DELAIS_DETECTION[i] : DELAIS_LIBERATION[i];
        if (presenceBrute != capteur.presence &&
            (!FILTRER_CAPTEURS || maintenant - capteur.dernierChangementMs >= delai)) {
            capteur.presence = presenceBrute;
            capteur.frontMontant = presenceBrute;
            capteur.frontDescendant = !presenceBrute;
            if (mode == DIAGNOSTIC) ecranAMettreAJour = true;
            if (DEBUG_SERIAL) Serial.printf("[S%u] %s\n", i, presenceBrute ? "MONTEE - colis": "DESCENTE - libre");
        }
    }
}

// ------------------------------------------------------------
// Communication avec le second ESP32 et reception des QR
// ------------------------------------------------------------
bool envoyerSession(uint32_t id) {
    sessionDemandee = id;
    attenteSession = true;
    envoiSessionMs = millis();
    if (!busInitialise) return false;
    uint8_t paquet[5] = {CMD_SESSION};
    ecrireUint32(paquet + 1, id);
    Wire1.beginTransmission(SLAVE_ADDR);
    Wire1.write(paquet, sizeof(paquet));
    return Wire1.endTransmission() == 0;
}

void enregistrerFacesQR(uint8_t masque) {
    masque &= MASQUE_QR_ACTIFS;
    if (!masque || !modeAutomatique() || defaut || !idColisEnLecture) return;
    Colis *colis = trouverColis(idColisEnLecture);
    if (!colis) {
        signalerDefaut("Scan sans colis");
        return;
    }
    uint8_t facesCombinees = colis->facesQR | masque;
    if (facesCombinees == colis->facesQR) return; // lectures repetees sans effet
    colis->facesQR = facesCombinees;
    colis->actions = actionsSelonFace(facesCombinees);
    ecranAMettreAJour = true;
    if (DEBUG_SERIAL) Serial.printf("[COLIS %lu] QR=%s, action=%s\n", (unsigned long)colis->id, nomFaceQR(facesCombinees), nomAction(colis->actions));
    if (qrAmbigu(facesCombinees)) signalerDefaut("QR ambigu");
}

void traiterQRLocal(Face f) {
    if (!(MASQUE_QR_ACTIFS & masqueFace(f))) return;
    if (mode == MANUEL && !defaut) {
        derniereFaceQR = f;
        ecranAMettreAJour = true;
    }
    else enregistrerFacesQR(masqueFace(f));
}

void lireEsclave() {
    uint32_t maintenant = millis();
    if (!busInitialise || maintenant - derniereInterrogationMs < I2C_INTERVALLE) return;
    derniereInterrogationMs = maintenant;
    uint8_t paquet[PACKET_SIZE] = {};
    size_t nombreOctets = Wire1.requestFrom(SLAVE_ADDR, PACKET_SIZE);
    if (nombreOctets == PACKET_SIZE) {
        for (uint8_t i = 0; i < PACKET_SIZE; i++) {
            paquet[i] = uint8_t(Wire1.read());
        }
    }
    while (Wire1.available()) Wire1.read();
    // Verifier le format du paquet avant d'utiliser les boutons et les QR.
    if (nombreOctets != PACKET_SIZE ||
        paquet[0] != SIGNATURE || paquet[1] != VERSION ||
        (paquet[6] & 0xF3) ||
        (paquet[7] != 0 && paquet[7] != AVANT && paquet[7] != ARRIERE) ||
        (paquet[10] & 0xF0) || paquet[11] > 1) {
        communicationOK = false;
        boutons = 0;
        couperVerins();
        boutonsBloques = 7;
        b4Disponible = false;
        if (communicationEtablie || modeAutomatique()) signalerDefaut("Liaison I2C");
        return;
    }
    bool premierPaquet = !communicationEtablie;
    communicationEtablie = true;
    communicationOK = true;
    dernierPaquetMs = millis();
    sessionRecue = lireUint32(paquet + 2);
    esclaveOccupe = paquet[11] != 0;
    boutons = paquet[10];
    uint16_t compteurRecu = uint16_t(paquet[8])|(uint16_t(paquet[9])<<8);
    bool nouveauQR = !premierPaquet && compteurRecu != compteurQREsclave;
    compteurQREsclave = compteurRecu;
    if (premierPaquet) {
        // synchronisation au demarrage, meme si l'esclave n'a pas redemarre
        if (!envoyerSession(0)) signalerDefaut("Sync I2C");
        ecranAMettreAJour = true;
        return;
    }
    if (attenteSession && sessionRecue == sessionDemandee) {
        attenteSession = false;
        ecranAMettreAJour = true;
    }
    if (!defaut && !attenteSession && sessionRecue != sessionDemandee) {
        signalerDefaut("Session I2C");
        return;
    }
    if (mode == MANUEL && !defaut && nouveauQR && (MASQUE_QR_ACTIFS & masqueFace(paquet[7]))) {
        derniereFaceQR = Face(paquet[7]);
        ecranAMettreAJour = true;
    }
    if (modeAutomatique() && !defaut && idColisEnLecture && !attenteSession && sessionRecue == idColisEnLecture) enregistrerFacesQR(paquet[6]);
}

// ------------------------------------------------------------
// Lecture du QR et entree des colis sous le portique
// ------------------------------------------------------------
void demarrerLectureQR() {
    if (idColisEnLecture || attenteSession) {
        signalerDefaut("Colis trop proches");
        return;
    }
    if (nombreColis == MAX_COLIS) {
        signalerDefaut("File pleine");
        return;
    }
    if (++dernierIdColis == 0) ++dernierIdColis;
    Colis colis;
    colis.id = dernierIdColis;
    fileColis[nombreColis++] = colis;
    idColisEnLecture = colis.id;
    debutLectureMs = millis();
    s0Libere = false;
    viderLecteurQR(uartGauche, etatQRGauche);
    viderLecteurQR(uartDroite, etatQRDroite);
    if (!envoyerSession(idColisEnLecture)) {
        signalerDefaut("Armement QR I2C");
        return;
    }
    if (DEBUG_SERIAL) Serial.printf("[COLIS %lu] entree S0\n", (unsigned long)idColisEnLecture);
    ecranAMettreAJour = true;
}

void gererEntreePortique() {
    if (capteurs[0].frontMontant) demarrerLectureQR();
    if (capteurs[0].frontDescendant && idColisEnLecture) {
        s0Libere = true;
        liberationS0Ms = millis();
    }
}

void terminerLectureQR() {
    if (!idColisEnLecture) return;
    uint32_t maintenant = millis();
    if (maintenant - debutLectureMs > QR_TIMEOUT) {
        signalerDefaut("Scan trop long");
        return;
    }
    // Attendre que le colis ait libere S0 et que les lecteurs aient termine.
    if (!s0Libere ||
        maintenant - liberationS0Ms < GARDE_QR_MS ||
        attenteSession || esclaveOccupe ||
        (ACTIVER_QR_GAUCHE && etatQRGauche.lectureEnCours) ||
        (ACTIVER_QR_DROITE && etatQRDroite.lectureEnCours) ||
        maintenant - dernierPaquetMs > I2C_INTERVALLE + 5 ||
        int32_t(dernierPaquetMs - (liberationS0Ms + GARDE_QR_MS)) < 0) {
        return;
    }
    Colis *colis = trouverColis(idColisEnLecture);
    if (!colis) {
        signalerDefaut("Fin scan invalide");
        return;
    }
    // La fenetre doit inclure physiquement les quatre zones de lecture.
    colis->lectureTerminee = true;
    if (!colis->facesQR) {
        colis->actions = actionsSelonFace(0);
        if (DEBUG_SERIAL) Serial.printf("[COLIS %lu] QR inconnu - action=%s\n", (unsigned long)colis->id, nomAction(colis->actions));
    }
    idColisEnLecture = 0;
    s0Libere = false;
    ecranAMettreAJour = true;
}

// Chaque station prepare le PREMIER colis n'ayant pas encore franchi CETTE station.
// Chaque station garde son colis jusqu'au depart de celui-ci.

// ------------------------------------------------------------
// Suivi des colis aux trois stations
// ------------------------------------------------------------
void preparerVerins() {
    for (uint8_t i = 0; i < 3 && !defaut; i++) {
        auto &station = stations[i];
        if (station.id || station.occupee) continue;
        Colis *colis = prochainColisStation(i);
        if (!colis || (!colis->facesQR && !colis->lectureTerminee)) {
            commanderVerin(i, false);
            continue;
        }
        if (capteurs[i + 1].presence || capteurs[i + 1].presenceBrute) {
            signalerDefaut("Zone non libre");
            return;
        }
        station.id = colis->id;
        commanderVerin(i, (colis->actions&(1u << i)) != 0);
        colis->prisEnCharge = true;
        ecranAMettreAJour = true;
        if (DEBUG_SERIAL) Serial.printf("[S%u] prepare colis %lu\n", i + 1, (unsigned long)colis->id);
    }
}

void suivreColis() {
    uint32_t maintenant = millis();
    for (uint8_t i = 0; i < 3 && !defaut; i++) {
        auto &station = stations[i];
        auto &capteur = capteurs[i + 1];
        uint8_t masqueStation = uint8_t(1u << i);
        if (capteur.frontMontant) {
            Colis *colis = trouverColis(station.id);
            if (!colis) {
                signalerDefaut("Colis non prepare");
                return;
            }
            if (station.occupee || (!colis->lectureTerminee && !colis->facesQR) || (colis->stationsAtteintes & masqueStation)) {
                signalerDefaut("Colis non prepare");
                return;
            }
            // Un colis long peut occuper S1, S2 et S3 en meme temps.
            // Il doit avoir ATTEINT les postes precedents, pas les avoir liberes.
            uint8_t stationsPrecedentes = uint8_t(masqueStation - 1);
            if ((colis->stationsAtteintes & stationsPrecedentes) != stationsPrecedentes) {
                signalerDefaut("Ordre arrivees");
                return;
            }
            colis->stationsAtteintes |= masqueStation;
            // Le verin a deja recu sa commande. Il n'y a pas de temporisation.
            // Si le QR est deja connu, S0 peut encore etre occupe.
            station.occupee = true;
            station.arriveeMs = maintenant;
            colis->prisEnCharge = true;
            ecranAMettreAJour = true;
        }
        if (capteur.frontDescendant) {
            Colis *colis = trouverColis(station.id);
            if (!station.occupee || !colis) {
                signalerDefaut("Depart inattendu");
                return;
            }
            // Front descendant LOGIQUE, filtre : zone optique liberee.
            // La position du capteur doit etre validee pour assurer le degagement MECANIQUE.
            colis->stationsLiberees |= masqueStation;
            if (DEBUG_SERIAL) Serial.printf("[S%u] colis %lu passe (angle non mesure)\n", i + 1, (unsigned long)colis->id);
            station = Station{};
            ecranAMettreAJour = true;
        }
        // Information seulement : un colis immobilise ne bloque pas la logique.
        if (ALERTE_COLIS_BLOQUE && station.occupee && !station.alerteEnvoyee && maintenant - station.arriveeMs >= ALERTE_COLIS_BLOQUE) {
            station.alerteEnvoyee = true;
            Serial.printf("[ALERTE] Colis %lu occupe S%u depuis %lu ms\n",
            (unsigned long)station.id, i + 1, (unsigned long)(maintenant - station.arriveeMs));
        }
    }
}

void retirerColisTermines() {
    // Ne retirer le colis que lorsque son scan et ses trois passages sont termines.
    while (nombreColis && fileColis[0].stationsLiberees == 7 && fileColis[0].lectureTerminee) {
        colisTraites++;
        if (DEBUG_SERIAL) Serial.printf("[COLIS %lu] S3 liberee, total=%lu (orientation non verifiee)\n", (unsigned long)fileColis[0].id, (unsigned long)colisTraites);
        for (uint8_t i = 1; i < nombreColis; i++) fileColis[i - 1] = fileColis[i];
        fileColis[--nombreColis] = Colis{};
        ecranAMettreAJour = true;
    }
}

// ------------------------------------------------------------
// Changement de mode et boutons
// ------------------------------------------------------------
void reinitialiserCapteurs() {
    for (uint8_t i = 0; i < 4; i++) {
        capteurs[i] = Capteur{};
        capteurs[i].presenceBrute = capteurs[i].presence = lirePresence(i);
        capteurs[i].dernierChangementMs = millis();
    }
}

void reinitialiserSuivi() {
    nombreColis = 0;
    idColisEnLecture = 0;
    s0Libere = false;
    for (auto &station: stations) station = Station{};
    viderLecteurQR(uartGauche, etatQRGauche);
    viderLecteurQR(uartDroite, etatQRDroite);
}

void changerMode() {
    // Aucun verrou de changement de mode : l'operateur vide le convoyeur
    // et verifie les mecanismes avant de repasser en automatique.
    // OFF = bobines non alimentees, pas un arret de securite pneumatique.
    couperVerins();
    reinitialiserSuivi();
    defaut = nullptr;
    derniereFaceQR = AUCUNE;
    boutonsBloques = boutons & 7u;
    // B4 : MANUEL -> AUTO LASER -> DIAGNOSTIC -> MANUEL.
    switch (mode) {
        case MANUEL:
            mode = AUTO;
            break;
        case AUTO:
            mode = DIAGNOSTIC;
            break;
        default:
            mode = MANUEL;
            break;
    }
    // Repartir des etats reels des capteurs pour ne pas creer de faux fronts.
    reinitialiserCapteurs();
    // Le compteur des colis termines et leurs numeros restent conserves.
    if (DEBUG_SERIAL) Serial.println(mode == AUTO ? "[MODE] AUTO LASER": mode == DIAGNOSTIC ? "[MODE] DIAGNOSTIC LASER": "[MODE] MANUEL");
    ecranAMettreAJour = true;
    // Resynchroniser les lecteurs distants sans condition prealable sur B4.
    if (!envoyerSession(0)) signalerDefaut("Sync I2C");
}

void gererBoutons() {
    if (!communicationOK) return; // aucune information fiable sur les boutons sans I2C
    bool b4 = (boutons & 8u) != 0;
    if (!b4) b4Disponible = true;
    else if (b4Disponible) {
        b4Disponible = false;
        changerMode();
        return; // conserver les trois relais OFF durant la transition
    }
    if (mode == DIAGNOSTIC) {
        couperVerins();
        return;
    }
    if (defaut || mode != MANUEL) return;
    // Un bouton maintenu lors de la transition ne commande rien avant relachement.
    boutonsBloques &= boutons & 7u;
    uint8_t boutonsActifs = boutons & uint8_t(~boutonsBloques) & 7u;
    for (uint8_t i = 0; i < 3; i++) commanderVerin(i, (boutonsActifs&(1u << BITS_BOUTONS_MANUELS[i])) != 0);
}

// ============================================================
// OLED 128 x 128 : manuel identique au dessin d'origine, sans relais.
// Auto : 4 lignes maximum, tableau QR / Action / Etat.
// ============================================================
void texteCentre(int y, const char* text) {
    oled.drawStr((128 - int(oled.getStrWidth(text)))/2, y, text);
}

void dessinerFace(int x, int y, int w, int h, const char* label, Face f) {
    bool selectionnee = derniereFaceQR == f;
    oled.setDrawColor(1);
    if (selectionnee) oled.drawBox(x, y, w, h);
    else oled.drawFrame(x, y, w, h);
    oled.setFont(u8g2_font_5x7_tr);
    oled.setDrawColor(selectionnee ? 0:1);
    oled.drawStr(x+(w - int(oled.getStrWidth(label)))/2, y+(h + 6)/2, label);
    oled.setDrawColor(1);
}

void afficherManuel() {
    oled.setFont(u8g2_font_6x10_tf);
    texteCentre(12, "POSITION QR");
    oled.drawHLine(0, 17, 128);
    oled.drawFrame(40, 49, 48, 38);
    oled.drawStr(49, 71, "COLIS");
    oled.drawVLine(64, 44, 5);
    oled.drawVLine(64, 87, 5);
    oled.drawHLine(37, 67, 3);
    oled.drawHLine(88, 67, 3);
    dessinerFace(44, 29, 40, 15, "AVANT", AVANT);
    dessinerFace(34, 92, 60, 15, "ARRIERE", ARRIERE);
    dessinerFace(2, 60, 35, 15, "GCH", GAUCHE);
    dessinerFace(91, 60, 35, 15, "DRT", DROITE);
    oled.drawHLine(0, 110, 128);
    oled.setFont(u8g2_font_6x10_tf);
    texteCentre(123, "MODE MANUEL");
}

void afficherAuto() {
    oled.setFont(u8g2_font_9x15B_tr);
    texteCentre(15, "AUTO LASER");
    oled.drawHLine(3, 20, 122);
    char ligne[32];
    oled.setFont(u8g2_font_5x7_tr);
    snprintf(ligne, sizeof(ligne), "Colis traites : %lu", (unsigned long)colisTraites);
    texteCentre(35, ligne);
    oled.drawHLine(3, 42, 122);
    oled.drawStr(1, 53, "#");
    oled.drawStr(22, 53, "QR");
    oled.drawStr(42, 53, "Action");
    oled.drawStr(88, 53, "Etat");
    oled.drawHLine(3, 57, 122);
    for (uint8_t i = 0; i < nombreColis && i < OLED_LIGNES; i++) {
        const auto &colis = fileColis[i];
        int y = 69 + i*14;
        oled.setFont(u8g2_font_4x6_tr);
        snprintf(ligne, sizeof(ligne), "#%02lu", (unsigned long)(colis.id%10000));
        oled.drawStr(0, y, ligne);
        oled.setFont(u8g2_font_5x7_tr);
        oled.drawStr(22, y, (!colis.facesQR && !colis.lectureTerminee) ? "...": nomFaceQR(colis.facesQR));
        if (colis.actions == 7) oled.setFont(u8g2_font_4x6_tr);
        oled.drawStr(42, y, nomAction(colis.actions));
        oled.setFont(u8g2_font_5x7_tr);
        oled.drawStr(88, y, colis.prisEnCharge ? "En cours": "A venir");
        if (i < OLED_LIGNES - 1) oled.drawHLine(3, y + 4, 122);
    }
}
// Page 3 : diagnostic des quatre lasers, sans commander les actionneurs.
// ETAT = presence filtree utilisee par le suivi automatique.
// OUT = niveau electrique brut, avant inversion et filtrage.
void afficherDiagnostic() {
    oled.setFont(u8g2_font_9x15B_tr);
    texteCentre(15, (CAPTEURS_AUTO[0] == LASER && CAPTEURS_AUTO[1] == LASER && CAPTEURS_AUTO[2] == LASER && CAPTEURS_AUTO[3] == LASER) ? "CAPTEURS LASER": "CAPTEURS");
    oled.drawHLine(0, 20, 128);
    oled.setFont(u8g2_font_5x7_tr);
    oled.drawStr(1, 32, "CAPTEUR");
    oled.drawStr(48, 32, "GPIO");
    oled.drawStr(70, 32, "ETAT");
    oled.drawStr(108, 32, "OUT");
    oled.drawHLine(0, 37, 128);
    const char* libelles[4] = {"S0 PORT", "S1 V1", "S2 V2", "S3 V3"};
    for (uint8_t i = 0; i < 4; i++) {
        int y = 50 + 16*i;
        char pin[4];
        snprintf(pin, sizeof(pin), "%u", unsigned(BROCHES_CAPTEURS[i]));
        oled.drawStr(1, y, libelles[i]);
        oled.drawStr(48, y, pin);
        oled.drawStr(70, y, capteurs[i].presence ? "DETECTE": "LIBRE");
        bool niveauHaut = digitalRead(BROCHES_CAPTEURS[i]) == HIGH;
        oled.drawStr(108, y, niveauHaut ? "HIGH": "LOW");
        oled.drawHLine(0, y + 5, 128);
    }
    if (!communicationOK || defaut) texteCentre(114, "DEFAUT / RELAIS OFF");
    else texteCentre(114, "RELAIS OFF");
    texteCentre(125, communicationOK ? "B4 : MANUEL": "I2C indisponible");
}

void actualiserOLED() {
    if (!ACTIVER_OLED) return;
    oled.clearBuffer();
    oled.setDrawColor(1);
    if (mode == DIAGNOSTIC) afficherDiagnostic();
    else if (defaut || !communicationOK || (attenteSession && mode == MANUEL)) {
        oled.setFont(u8g2_font_6x10_tf);
        texteCentre(17, defaut ? "DEFAUT": "ATTENTE I2C");
        oled.drawHLine(0, 24, 128);
        oled.setFont(u8g2_font_5x7_tr);
        if (defaut) {
            texteCentre(47, defaut);
            texteCentre(75, "Vider le convoyeur");
            texteCentre(90, "B4 : changer mode");
        }
    } else if (mode == MANUEL) afficherManuel();
    else afficherAuto();
    oled.sendBuffer();
    ecranAMettreAJour = false;
    dernierAffichageMs = millis();
}

// ------------------------------------------------------------
// Initialisation du materiel
// ------------------------------------------------------------
void setup() {
    Serial.begin(SERIAL_BAUDRATE);
    for (uint8_t i = 0; i < 3; i++) {
        digitalWrite(BROCHES_RELAIS[i], RELAIS_OFF);
        pinMode(BROCHES_RELAIS[i], OUTPUT);
        digitalWrite(BROCHES_RELAIS[i], RELAIS_OFF);
    }
    // GPIO4 = ancien R4, non utilise ; le garder inactif si le module est encore cable.
    digitalWrite(PIN_RELAIS_INUTILISE, RELAIS_OFF);
    pinMode(PIN_RELAIS_INUTILISE, OUTPUT);
    digitalWrite(PIN_RELAIS_INUTILISE, RELAIS_OFF);
    for (uint8_t pin: BROCHES_CAPTEURS) pinMode(pin, INPUT_PULLUP);
    reinitialiserCapteurs();
    uartGauche.begin(QR_BAUDRATE, SERIAL_8N1, QR_GAUCHE_RX, QR_GAUCHE_TX);
    uartDroite.begin(QR_BAUDRATE, SERIAL_8N1, QR_DROITE_RX, QR_DROITE_TX);
    if (ACTIVER_OLED) {
        oled.begin();
        oled.setBusClock(OLED_FREQUENCE_I2C);
    }
    busInitialise = Wire1.begin(LINK_SDA, LINK_SCL, I2C_FREQUENCE);
    Wire1.setTimeOut(I2C_TIMEOUT_BUS);
    Serial.println(ACTIVER_VERINS ? "[BOOT] COMMANDES PHYSIQUES AUTORISEES": "[BOOT] SIMULATION - relais physiques OFF");
    if (!busInitialise) signalerDefaut("Init I2C");
    actualiserOLED();
}

// ------------------------------------------------------------
// Boucle principale
// ------------------------------------------------------------
void loop() {
    lireCapteurs();
    // S0 ouvre la fenetre avant de lire les QR ; aucun QR seul ne cree de colis.
    if (modeAutomatique() && !defaut) gererEntreePortique();
    lireLecteurQR(uartGauche, etatQRGauche, GAUCHE, traiterQRLocal);
    lireLecteurQR(uartDroite, etatQRDroite, DROITE, traiterQRLocal);
    lireEsclave();
    gererBoutons();

    // Verifier que l'esclave a bien confirme la session de lecture.
    if (!defaut && communicationEtablie && attenteSession &&
        millis() - envoiSessionMs > I2C_TIMEOUT_SESSION) {
        signalerDefaut("Sync QR trop longue");
    }

    if (modeAutomatique() && !defaut) {
        terminerLectureQR();
        if (!defaut) suivreColis();
        if (!defaut) retirerColisTermines();
        if (!defaut) preparerVerins();
    }
    // Rafraichir l'ecran seulement si necessaire.
    if (ACTIVER_OLED && ecranAMettreAJour &&
        millis() - dernierAffichageMs >= OLED_RAFRAICHISSEMENT) {
        actualiserOLED();
    }
    delay(1);
}

// Banc PMI, ESP32-S3 : trois VL53L0X et un OLED SH1107 128x128.
// Version diagnostic : traces de demarrage, etat du bus I2C, temps de mesure et d'affichage.
#include <Arduino.h>
#include <Wire.h>
#include <U8g2lib.h>
#include <VL53L0X.h>
#include <cstdio>
#include <cstring>
#include <cstdarg>
#include "driver/gpio.h"

constexpr uint8_t SDA_PIN = 8, SCL_PIN = 9;
constexpr uint8_t XSHUT[] = {1, 2, 39};
constexpr uint8_t ADRESSES[] = {0x30, 0x31, 0x32};
constexpr uint8_t NB = 3, USINE = 0x29, OLED_ADR = 0x3C;
constexpr uint32_t REESSAI_MS = 2000;
// true : tests electriques du bus en boucle, sans pilote VL53L0X ni OLED. false : banc normal.
constexpr bool MODE_ISOLEMENT = true;

// Pas de broches passees a U8g2 : Wire est demarre une seule fois dans setup().
U8G2_SH1107_PIMORONI_128X128_F_HW_I2C oled(U8G2_R0, U8X8_PIN_NONE);
struct Module {
    VL53L0X tof;
    bool pret = false;
    uint32_t dernierEchec = 0;
    char affiche[17] = {};
    // Statistiques sur la periode de bilan
    uint32_t nbMesures = 0, sommeMesureUs = 0, maxMesureUs = 0, nbEchecs = 0;
};
Module modules[NB];
// Copie initiale a l'adresse 0x29 pour redemarrer un seul capteur par XSHUT.
const VL53L0X piloteUsine;
bool oledOk = false;
uint32_t sommeOledUs = 0, maxOledUs = 0, nbOled = 0, maxBoucleUs = 0;

// Journal de demarrage conserve en RAM et repete par une tache de surveillance,
// pour ne pas le perdre si le moniteur serie se connecte apres le reset.
char journal[4096];
size_t lgJournal = 0;
volatile const char* etape = "debut";
volatile uint32_t debutEtape = 0;
volatile uint8_t adresseScan = 0;

void jlog(const char* fmt, ...) {
    char ligne[160];
    va_list ap; va_start(ap, fmt);
    vsnprintf(ligne, sizeof(ligne), fmt, ap);
    va_end(ap);
    Serial.print(ligne);
    size_t n = strlen(ligne);
    if (lgJournal + n < sizeof(journal) - 1) {
        memcpy(journal + lgJournal, ligne, n);
        lgJournal += n;
        journal[lgJournal] = 0;
    }
}

void setEtape(const char* e) { etape = e; debutEtape = millis(); jlog("[ETAPE] %s\n", e); }

void surveillance(void*) {
    uint32_t k = 0;
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(3000));
        ++k;
        Serial.printf("[VIVANT] t=%lu ms, etape='%s' depuis %lu ms, adr=0x%02X SDA=%d SCL=%d\n",
                      (unsigned long)millis(), (const char*)etape,
                      (unsigned long)(millis() - debutEtape), (unsigned)adresseScan,
                      gpio_get_level((gpio_num_t)SDA_PIN), gpio_get_level((gpio_num_t)SCL_PIN));
        if (k % 4 == 1) {
            Serial.println("----- JOURNAL DEMARRAGE -----");
            Serial.print(journal);
            Serial.println("----- FIN JOURNAL -----");
        }
    }
}

void eteindre(uint8_t pin) {
    pinMode(pin, OUTPUT);
    digitalWrite(pin, LOW);
}

uint8_t sonder(uint8_t adresse) {
    Wire.beginTransmission(adresse);
    return Wire.endTransmission();
}

void scanner(const char* nomEtape) {
    jlog("[SCAN %s]", nomEtape);
    uint8_t n = 0;
    for (uint8_t a = 0x08; a < 0x78; ++a) {
        adresseScan = a;
        if (sonder(a) == 0) { jlog(" 0x%02X", a); ++n; }
    }
    jlog(n ? "\n" : " aucun peripherique\n");
}

// Verifie que SDA et SCL sont au repos (HIGH) avant d'utiliser le bus.
// Si SDA est tenu bas par un esclave bloque, envoie 9 impulsions d'horloge.
void verifierBus() {
    pinMode(SDA_PIN, INPUT_PULLUP);
    pinMode(SCL_PIN, INPUT_PULLUP);
    delay(2);
    int sda = digitalRead(SDA_PIN), scl = digitalRead(SCL_PIN);
    jlog("[BUS] repos : SDA=%d SCL=%d (attendu 1 1)\n", sda, scl);
    if (scl == 0) jlog("[BUS] SCL bas : court-circuit ou peripherique qui bloque l'horloge\n");
    if (sda == 0 && scl == 1) {
        jlog("[BUS] SDA bloque bas : tentative de deblocage (9 impulsions SCL)\n");
        pinMode(SCL_PIN, OUTPUT_OPEN_DRAIN);
        for (int k = 0; k < 9 && digitalRead(SDA_PIN) == 0; ++k) {
            digitalWrite(SCL_PIN, LOW);  delayMicroseconds(10);
            digitalWrite(SCL_PIN, HIGH); delayMicroseconds(10);
        }
        pinMode(SCL_PIN, INPUT_PULLUP);
        jlog("[BUS] apres deblocage : SDA=%d\n", digitalRead(SDA_PIN));
    }
}

// Tire chaque ligne a la masse puis relit les deux lignes.
// Attendu : la ligne tiree lit 0, l'autre reste a 1.
void testerLignes() {
    const uint8_t p[2] = {SDA_PIN, SCL_PIN};
    const char* nom[2] = {"SDA", "SCL"};
    for (int k = 0; k < 2; ++k) {
        pinMode(p[0], INPUT_PULLUP); pinMode(p[1], INPUT_PULLUP);
        pinMode(p[k], OUTPUT_OPEN_DRAIN);
        digitalWrite(p[k], LOW);
        delayMicroseconds(50);
        int a = digitalRead(p[0]), b = digitalRead(p[1]);
        jlog("[LIGNES] %s tire bas -> SDA=%d SCL=%d %s\n", nom[k], a, b,
             (k == 0 ? (a == 0 && b == 1) : (a == 1 && b == 0)) ? "OK"
             : (a == 0 && b == 0) ? "COURT-CIRCUIT SDA-SCL ?" : "LIGNE NE DESCEND PAS ?");
        pinMode(p[k], INPUT_PULLUP);
    }
}

// Tensions lues par l'ADC (GPIO 8 et 9), sans tirage interne.
// Repos ~3100 mV : rappels externes alimentes. Repos proche de 0 : rappels absents ou
// rail 3,3 V coupe, et dans ce cas SDA et SCL paraissent reliees sans court-circuit.
// Repos haut et ligne libre proche de 0 quand l'autre est tiree bas : vrai court-circuit.
void mesurerTensions() {
    const uint8_t p[2] = {SDA_PIN, SCL_PIN};
    const char* nom[2] = {"SDA", "SCL"};
    pinMode(p[0], INPUT); pinMode(p[1], INPUT);
    delay(5);
    unsigned a = analogReadMilliVolts(p[0]), b = analogReadMilliVolts(p[1]);
    jlog("[TENSION] repos sans tirage interne : SDA=%u mV SCL=%u mV\n", a, b);
    for (int k = 0; k < 2; ++k) {
        pinMode(p[1-k], INPUT);
        pinMode(p[k], OUTPUT_OPEN_DRAIN);
        digitalWrite(p[k], LOW);
        delay(5);
        unsigned mv = analogReadMilliVolts(p[1-k]);
        jlog("[TENSION] %s tire bas -> %s=%u mV\n", nom[k], nom[1-k], mv);
        pinMode(p[k], INPUT);
    }
    pinMode(p[0], INPUT_PULLUP); pinMode(p[1], INPUT_PULLUP);
}

// Sonde seulement les adresses utiles, sur une paire de broches donnee.
void scanRapide(uint8_t sda, uint8_t scl) {
    Wire.begin(sda, scl, 100000);
    Wire.setTimeOut(20);
    const uint8_t adr[] = {0x29, 0x30, 0x31, 0x32, 0x3C, 0x3D};
    jlog("[SCAN RAPIDE SDA=%u SCL=%u]", sda, scl);
    for (uint8_t a : adr) {
        adresseScan = a;
        uint32_t t0 = millis();
        uint8_t code = sonder(a);
        jlog(" 0x%02X:%s(%lums)", a, code == 0 ? "ACK" : code == 2 ? "nack" : "ERR", (unsigned long)(millis() - t0));
        if (code != 0 && code != 2) jlog("[c%u]", code);
    }
    jlog("\n");
    Wire.end();
}

// Repete les tests electriques et le scan, capteur par capteur. Ne rend jamais la main.
void isolement() {
    const uint8_t p[2] = {SDA_PIN, SCL_PIN};
    for (uint32_t cycle = 1;; ++cycle) {
        for (uint8_t x : XSHUT) eteindre(x);
        // Tension de la ligne libre, 20 fois : l'ecart min/max revele un contact instable.
        unsigned repos[2] = {9999, 9999}, mn[2] = {9999, 9999}, mx[2] = {0, 0};
        unsigned faux[2] = {0, 0};
        for (int n = 0; n < 20; ++n) {
            for (int k = 0; k < 2; ++k) {
                pinMode(p[0], INPUT); pinMode(p[1], INPUT);
                delay(2);
                repos[k] = min(repos[k], (unsigned)analogReadMilliVolts(p[k]));
                pinMode(p[1-k], INPUT);
                pinMode(p[k], OUTPUT_OPEN_DRAIN);
                digitalWrite(p[k], LOW);
                delay(2);
                unsigned mv = analogReadMilliVolts(p[1-k]);
                mn[k] = min(mn[k], mv); mx[k] = max(mx[k], mv);
                // Meme essai en lecture numerique avec tirage interne (utile sans module).
                pinMode(p[1-k], INPUT_PULLUP);
                delay(2);
                if (digitalRead(p[1-k]) == 0) ++faux[k];
                pinMode(p[k], INPUT);
            }
            delay(20);
        }
        Serial.printf("[ISO %lu] repos SDA=%u SCL=%u mV | SDA bas: SCL=%u..%u mV, faux %u/20 | SCL bas: SDA=%u..%u mV, faux %u/20\n",
                      (unsigned long)cycle, repos[0], repos[1], mn[0], mx[0], faux[0], mn[1], mx[1], faux[1]);
        // Adresses presentes : XSHUT tous bas, puis un seul capteur reveille a la fois.
        Wire.begin(SDA_PIN, SCL_PIN, 100000);
        Wire.setTimeOut(20);
        Serial.printf("[ISO %lu] codes (0=repond 2=absent 5=bus bloque) :", (unsigned long)cycle);
        Serial.printf(" tous eteints 0x29=%u", sonder(USINE));
        Serial.printf(" OLED 0x3C=%u", sonder(OLED_ADR));
        for (uint8_t i = 0; i < NB; ++i) {
            pinMode(XSHUT[i], INPUT);
            delay(50);
            uint8_t code = sonder(USINE);
            eteindre(XSHUT[i]);
            delay(5);
            Serial.printf(" | C%u 0x29=%u", unsigned(i+1), code);
        }
        Serial.println();
        Wire.end();
        delay(1000);
    }
}

// Zone de 96 x 16 pixels, alignee sur les tuiles de 8 x 8 de U8g2.
void afficher(uint8_t i, const char* valeur) {
    Module &m = modules[i];
    if (strcmp(m.affiche, valeur) == 0) return;
    snprintf(m.affiche, sizeof(m.affiche), "%s", valeur);
    if (!oledOk) return;
    uint32_t t0 = micros();
    const uint8_t y = 32 + 32*i;
    oled.setDrawColor(0);
    oled.drawBox(32, y, 96, 16);
    oled.setDrawColor(1);
    oled.drawStr(32, y+12, m.affiche);
    oled.updateDisplayArea(4, y/8, 12, 2);
    uint32_t dt = micros() - t0;
    sommeOledUs += dt; ++nbOled; if (dt > maxOledUs) maxOledUs = dt;
}

void echec(uint8_t i, const char* raison, unsigned code) {
    eteindre(XSHUT[i]);
    modules[i].pret = false;
    ++modules[i].nbEchecs;
    jlog("[ERR] t=%lu ms C%u GPIO %u cible 0x%02X : %s (code %u)\n",
                  (unsigned long)millis(), unsigned(i+1), unsigned(XSHUT[i]),
                  unsigned(ADRESSES[i]), raison, code);
    afficher(i, raison);
    modules[i].dernierEchec = millis();
}

void initialiser(uint8_t i) {
    Module &m = modules[i];
    if (sonder(USINE) == 0) { echec(i, "Conflit 0x29", 0); return; }
    if (sonder(ADRESSES[i]) == 0) { echec(i, "Adr occupee", 0); return; }

    pinMode(XSHUT[i], INPUT);
    delay(50);
    uint8_t code = sonder(USINE);
    if (code) { echec(i, "Absent", code); return; }
    m.tof = piloteUsine;
    m.tof.setTimeout(150);
    if (!m.tof.init()) { echec(i, "Erreur init", m.tof.last_status); return; }
    m.tof.setAddress(ADRESSES[i]);
    code = m.tof.last_status;
    if (!code) code = sonder(ADRESSES[i]);
    if (code || sonder(USINE) == 0) { echec(i, "Adr invalide", code); return; }

    m.pret = true;
    jlog("[INIT] C%u OK a 0x%02X\n", unsigned(i+1), unsigned(ADRESSES[i]));
}

void mesurer(uint8_t i) {
    Module &m = modules[i];
    uint8_t code = sonder(ADRESSES[i]);
    if (code) { echec(i, "Perte I2C", code); return; }
    uint32_t t0 = micros();
    uint16_t mm = m.tof.readRangeSingleMillimeters();
    uint32_t dt = micros() - t0;
    m.sommeMesureUs += dt; ++m.nbMesures; if (dt > m.maxMesureUs) m.maxMesureUs = dt;
    code = m.tof.last_status;
    if (m.tof.timeoutOccurred()) { echec(i, "Timeout", code); return; }
    if (code || mm == 0xFFFF) { echec(i, "Erreur I2C", code); return; }
    char valeur[16];
    if (mm == 0 || mm > 2000) snprintf(valeur, sizeof(valeur), "Hors plage");
    else snprintf(valeur, sizeof(valeur), "%u mm", unsigned(mm));
    afficher(i, valeur);
}

void setup() {
    Serial.begin(115200);
    // Laisse le temps au moniteur serie USB de se reconnecter apres le reset.
    uint32_t t = millis();
    while (!Serial && millis() - t < 3000) delay(10);
    delay(200);
    jlog("===== BOOT banc PMI diag =====\n");
    if (MODE_ISOLEMENT) isolement();
    xTaskCreatePinnedToCore(surveillance, "surv", 4096, nullptr, 1, nullptr, 0);

    for (uint8_t pin : XSHUT) eteindre(pin);
    setEtape("verif bus");
    verifierBus();

    setEtape("test lignes");
    testerLignes();
    mesurerTensions();
    setEtape("scan rapide 8/9 puis 9/8");
    scanRapide(SDA_PIN, SCL_PIN);
    scanRapide(SCL_PIN, SDA_PIN);

    setEtape("Wire.begin");
    bool okWire = Wire.begin(SDA_PIN, SCL_PIN, 100000);
    Wire.setTimeOut(50);
    jlog("[BUS] Wire.begin %s\n", okWire ? "OK" : "ECHEC");

    setEtape("scan XSHUT bas");
    scanner("XSHUT bas");
    oledOk = (sonder(OLED_ADR) == 0);
    jlog("[OLED] 0x3C %s\n", oledOk ? "repond" : "NE REPOND PAS");

    uint32_t t0 = millis();
    if (oledOk) {
        setEtape("oled.begin");
        oled.setBusClock(100000);
        oled.begin();
        jlog("[OLED] begin termine en %lu ms\n", (unsigned long)(millis() - t0));
    }

    if (oledOk) {
        setEtape("oled premier ecran");
        t0 = millis();
        oled.clearBuffer();
        oled.setFont(u8g2_font_7x13B_tf);
        oled.drawStr(0, 15, "DISTANCES (mm)");
        oled.drawHLine(0, 21, 128);
        const char* noms[] = {"C1", "C2", "C3"};
        for (uint8_t i=0; i<NB; ++i) oled.drawStr(2, 44 + 32*i, noms[i]);
        oled.sendBuffer();
        jlog("[OLED] premier ecran envoye en %lu ms\n", (unsigned long)(millis() - t0));
    }

    setEtape("init capteurs");
    for (uint8_t i=0; i<NB; ++i) initialiser(i);
    setEtape("scan apres init");
    scanner("apres init");
    setEtape("loop");
}

void loop() {
    static uint32_t dernierBilan = 0;
    uint32_t debut = micros();
    for (uint8_t i=0; i<NB; ++i) {
        Module &m = modules[i];
        if (!m.pret && millis() - m.dernierEchec >= REESSAI_MS) initialiser(i);
        if (m.pret) mesurer(i);
    }
    uint32_t dureeBoucle = micros() - debut;
    if (dureeBoucle > maxBoucleUs) maxBoucleUs = dureeBoucle;

    if (millis() - dernierBilan >= 2000) {
        uint32_t periode = millis() - dernierBilan;
        dernierBilan = millis();
        Serial.printf("[MES] C1 %s | C2 %s | C3 %s\n",
                      modules[0].affiche, modules[1].affiche, modules[2].affiche);
        for (uint8_t i=0; i<NB; ++i) {
            Module &m = modules[i];
            Serial.printf("[TPS] C%u %s n=%lu (%.1f Hz) moy=%lu ms max=%lu ms echecs=%lu\n",
                          unsigned(i+1), m.pret ? "pret" : "HS",
                          (unsigned long)m.nbMesures, m.nbMesures * 1000.0f / periode,
                          (unsigned long)(m.nbMesures ? m.sommeMesureUs / m.nbMesures / 1000 : 0),
                          (unsigned long)(m.maxMesureUs / 1000), (unsigned long)m.nbEchecs);
            m.nbMesures = m.sommeMesureUs = m.maxMesureUs = 0;
        }
        Serial.printf("[TPS] OLED n=%lu moy=%lu ms max=%lu ms | boucle max=%lu ms\n",
                      (unsigned long)nbOled,
                      (unsigned long)(nbOled ? sommeOledUs / nbOled / 1000 : 0),
                      (unsigned long)(maxOledUs / 1000), (unsigned long)(maxBoucleUs / 1000));
        nbOled = sommeOledUs = maxOledUs = maxBoucleUs = 0;
    }
    delay(1);
}

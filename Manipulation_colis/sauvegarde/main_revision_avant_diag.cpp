// Banc PMI, ESP32-S3 : trois VL53L0X et un OLED SH1107 128x128.
#include <Arduino.h>
#include <Wire.h>
#include <U8g2lib.h>
#include <VL53L0X.h>
#include <cstdio>
#include <cstring>

constexpr uint8_t XSHUT[] = {1, 2, 39};
constexpr uint8_t ADRESSES[] = {0x30, 0x31, 0x32};
constexpr uint8_t NB = 3, USINE = 0x29;
constexpr uint32_t REESSAI_MS = 2000;

U8G2_SH1107_PIMORONI_128X128_F_HW_I2C oled(U8G2_R0, U8X8_PIN_NONE, 9, 8);
struct Module {
    VL53L0X tof;
    bool pret = false;
    uint32_t dernierEchec = 0;
    char affiche[17] = {};
};
Module modules[NB];
// Copie initiale a l'adresse 0x29 pour redemarrer un seul capteur par XSHUT.
const VL53L0X piloteUsine;

void eteindre(uint8_t pin) {
    pinMode(pin, OUTPUT);
    digitalWrite(pin, LOW);
}

uint8_t sonder(uint8_t adresse) {
    Wire.beginTransmission(adresse);
    return Wire.endTransmission();
}

// Zone de 96 x 16 pixels, alignee sur les tuiles de 8 x 8 de U8g2.
void afficher(uint8_t i, const char* valeur) {
    Module &m = modules[i];
    if (strcmp(m.affiche, valeur) == 0) return;
    snprintf(m.affiche, sizeof(m.affiche), "%s", valeur);
    const uint8_t y = 32 + 32*i;
    oled.setDrawColor(0);
    oled.drawBox(32, y, 96, 16);
    oled.setDrawColor(1);
    oled.drawStr(32, y+12, m.affiche);
    oled.updateDisplayArea(4, y/8, 12, 2);
}

void echec(uint8_t i, const char* raison, unsigned code) {
    eteindre(XSHUT[i]);
    modules[i].pret = false;
    Serial.printf("C%u GPIO %u cible 0x%02X : %s (code %u)\n",
                  unsigned(i+1), unsigned(XSHUT[i]), unsigned(ADRESSES[i]), raison, code);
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
    Serial.printf("C%u OK a 0x%02X\n", unsigned(i+1), unsigned(ADRESSES[i]));
}

void mesurer(uint8_t i) {
    Module &m = modules[i];
    uint8_t code = sonder(ADRESSES[i]);
    if (code) { echec(i, "Perte I2C", code); return; }
    uint16_t mm = m.tof.readRangeSingleMillimeters();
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
    for (uint8_t pin : XSHUT) eteindre(pin);
    oled.begin();
    oled.setBusClock(100000);
    Wire.setClock(100000);
    Wire.setTimeOut(50);
    oled.clearBuffer();
    oled.setFont(u8g2_font_7x13B_tf);
    oled.drawStr(0, 15, "DISTANCES (mm)");
    oled.drawHLine(0, 21, 128);
    const char* noms[] = {"C1", "C2", "C3"};
    for (uint8_t i=0; i<NB; ++i) oled.drawStr(2, 44 + 32*i, noms[i]);
    oled.sendBuffer();
    for (uint8_t i=0; i<NB; ++i) initialiser(i);
}

void loop() {
    static uint32_t dernierBilan = 0;
    for (uint8_t i=0; i<NB; ++i) {
        Module &m = modules[i];
        if (!m.pret && millis() - m.dernierEchec >= REESSAI_MS) initialiser(i);
        if (m.pret) mesurer(i);
    }
    if (millis() - dernierBilan >= 1000) {
        dernierBilan = millis();
        Serial.printf("C1 %s | C2 %s | C3 %s\n",
                      modules[0].affiche, modules[1].affiche, modules[2].affiche);
    }
    delay(1);
}

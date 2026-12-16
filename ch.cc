#include <Arduino.h>
#include <Wire.h>
#include <U8g2lib.h>
#include <cstdio>

enum Mode : uint8_t { MANUAL, AUTO, DIAGNOSTIC, AUTO_MIXTE };
enum TypeCapteur : uint8_t { IR, LASER };
enum Action : uint8_t { AUCUNE_ACTION=0, V1=1, V2=2, V3=4 };

// ============================================================
// B-ORIENT - CONFIGURATION UTILISATEUR
// Modifier les valeurs ci-dessous, puis recompiler et televerser.
// Toutes les durees sont en millisecondes (ms).
// Les valeurs par defaut reprennent le dernier code maitre.
// ============================================================

// 1. GENERAL : true = activer ; false = desactiver.
constexpr bool ACTIVER_VERINS = true; // false : simulation, relais physiques OFF
constexpr bool VERIFIER_TEMPS_VERINS = true; // false : pas de controle temporel (essais seulement)
constexpr bool FILTRER_CAPTEURS = true; // false : reaction sur changement brut (risque de faux fronts)
constexpr bool ACTIVER_GARDE_QR = true; // false : supprimer uniquement la garde apres S0
constexpr bool DEBUG_SERIAL = true; // false : masquer les traces normales (defauts conserves)
constexpr bool ACTIVER_OLED = true; // false : pas d'initialisation ni de rafraichissement
constexpr Mode MODE_DEMARRAGE = MANUAL; // MANUAL, AUTO, DIAGNOSTIC, AUTO_MIXTE
// Convoyeur vide au demarrage et a chaque changement de mode.

// 2. BROCHAGE : ne modifier que si le cablage physique change.
constexpr uint8_t PIN_S0=12, PIN_S1=13, PIN_S2=14, PIN_S3=21;
constexpr uint8_t PIN_V1=7, PIN_V2=6, PIN_V3=5;
constexpr uint8_t PIN_RELAIS_INUTILISE=4; // ancien R4, maintenu OFF
constexpr uint8_t QR_GAUCHE_RX=15, QR_GAUCHE_TX=16;
constexpr uint8_t QR_DROITE_RX=17, QR_DROITE_TX=18;
constexpr uint8_t LINK_SDA=10, LINK_SCL=11;
constexpr uint8_t OLED_SDA=8, OLED_SCL=9;
constexpr uint8_t RELAIS_ACTIF=LOW; // LOW ou HIGH, selon le module relais
// Boutons B1/B2/B3 : valeurs 1, 2 ou 3 (une fois chacune).
constexpr uint8_t BOUTON_V1=3, BOUTON_V2=2, BOUTON_V3=1;

// 3. CAPTEURS : IR = KY-032 ; LASER = LDR + faisceau.
constexpr uint8_t DETECTION_IR=LOW; // LOW ou HIGH selon la sortie du capteur
constexpr uint8_t DETECTION_LASER=HIGH; // HIGH = faisceau coupe ; LOW si module inverse
// Ordre des capteurs : S0, S1, S2, S3. Choisir IR ou LASER pour chacun.
// Le diagnostic (page 3) utilise le profil AUTO.
constexpr TypeCapteur CAPTEURS_AUTO[4]={LASER,LASER,LASER,LASER};
constexpr TypeCapteur CAPTEURS_MIXTE[4]={IR,LASER,LASER,LASER};

// 4. FILTRAGE : 0 = aucune attente pour le front concerne.
// Augmenter si faux fronts ; diminuer si deux colis sont confondus.
constexpr uint32_t TEMPS_DETECTION_S0=25, TEMPS_LIBERATION_S0=200;
constexpr uint32_t TEMPS_DETECTION_S1=25, TEMPS_LIBERATION_S1=200;
constexpr uint32_t TEMPS_DETECTION_S2=25, TEMPS_LIBERATION_S2=200;
constexpr uint32_t TEMPS_DETECTION_S3=25, TEMPS_LIBERATION_S3=200;

// 5. VERINS : aucune attente bloquante ! Temps estimes a mesurer sur le banc.
// Utilises uniquement si VERIFIER_TEMPS_VERINS=true.
// Un temps ecoule ne prouve PAS la position physique du verin.
constexpr uint32_t TEMPS_SORTIE_V1=500, TEMPS_RENTREE_V1=500;
constexpr uint32_t TEMPS_SORTIE_V2=500, TEMPS_RENTREE_V2=500;
constexpr uint32_t TEMPS_SORTIE_V3=500, TEMPS_RENTREE_V3=500;

// 6. ACTIONS : AUCUNE_ACTION, V1, V2, V3 ou combinaison avec |.
// Exemples : V1 | V2, V2 | V3, V1 | V2 | V3.
// Les actions mecaniques sont appliquees au fil du passage aux stations.
constexpr uint8_t ACTION_QR_GAUCHE=V1;
constexpr uint8_t ACTION_QR_DROITE=V3;
constexpr uint8_t ACTION_QR_AVANT=AUCUNE_ACTION;
constexpr uint8_t ACTION_QR_ARRIERE=V1 | V2;
constexpr uint8_t ACTION_QR_INCONNU=AUCUNE_ACTION; // recommande : ne pas tourner sans QR valide

// 7. QR : true = prendre en compte la lecture ; false = ignorer cette face.
// Les lecteurs distants continuent de fonctionner sur l'esclave (protocole inchange).
constexpr bool ACTIVER_QR_GAUCHE=true;
constexpr bool ACTIVER_QR_DROITE=true;
constexpr bool ACTIVER_QR_AVANT=true;
constexpr bool ACTIVER_QR_ARRIERE=true;
constexpr uint32_t QR_BAUDRATE=9600; // doit correspondre aux lecteurs locaux
constexpr uint32_t QR_FIN_TRAME=80; // fin de lecture en l'absence de terminateur
constexpr uint32_t QR_GARDE_APRES_COLIS=150; // garde apres liberation filtree de S0
constexpr uint32_t QR_TIMEOUT=8000; // duree maximale d'une session QR
constexpr unsigned QR_OCTETS_PAR_BOUCLE=256; // budget UART par tour (>=1)

// 8. COMMUNICATION MAITRE-ESCLAVE : conserver le protocole V2.
constexpr uint32_t I2C_FREQUENCE=100000; // Hz, doit convenir aux deux cartes
constexpr uint32_t I2C_INTERVALLE=30; // periode d'interrogation
constexpr uint32_t I2C_TIMEOUT_SESSION=300; // accusé de reception de session
constexpr uint16_t I2C_TIMEOUT_BUS=30; // timeout d'une transaction
constexpr uint32_t SERIAL_BAUDRATE=115200; // moniteur serie

// 9. GESTION DES DEFAUTS ET MULTICOLIS
constexpr uint32_t TEMPS_MAX_ATTENTE_STATION=30000;
constexpr uint32_t TEMPS_MAX_COLIS_BLOQUE=10000;
constexpr uint8_t MAX_COLIS=16; // 1 a 255, nombre de colis suivis

// 10. OLED SH1107 128x128
constexpr uint32_t OLED_FREQUENCE_I2C=400000; // Hz
constexpr uint32_t OLED_RAFRAICHISSEMENT=80; // intervalle minimal entre envois
constexpr uint8_t OLED_LIGNES=4; // 1 a 4 (place disponible sur l'ecran)

// ============================================================
// PROGRAMME PRINCIPAL - NE PAS MODIFIER POUR UN SIMPLE REGLAGE
// ============================================================

constexpr uint8_t SLAVE_ADDR=0x42;
constexpr uint8_t SIGNATURE=0xA5, VERSION=2, CMD_SESSION=0xC1;
constexpr uint8_t PACKET_SIZE=12;
constexpr uint8_t SENSOR_PINS[4]={PIN_S0,PIN_S1,PIN_S2,PIN_S3};
constexpr uint8_t RELAY_PINS[3]={PIN_V1,PIN_V2,PIN_V3};
constexpr uint8_t RELAY_ON=RELAIS_ACTIF, RELAY_OFF=RELAIS_ACTIF==LOW?HIGH:LOW;
constexpr uint32_t SENSOR_ON_MS[4]={TEMPS_DETECTION_S0,TEMPS_DETECTION_S1,TEMPS_DETECTION_S2,TEMPS_DETECTION_S3};
constexpr uint32_t SENSOR_OFF_MS[4]={TEMPS_LIBERATION_S0,TEMPS_LIBERATION_S1,TEMPS_LIBERATION_S2,TEMPS_LIBERATION_S3};
constexpr uint32_t SETTLE_OUT_MS[3]={TEMPS_SORTIE_V1,TEMPS_SORTIE_V2,TEMPS_SORTIE_V3};
constexpr uint32_t SETTLE_IN_MS[3]={TEMPS_RENTREE_V1,TEMPS_RENTREE_V2,TEMPS_RENTREE_V3};
constexpr uint8_t MANUAL_BUTTON_BITS[3]={BOUTON_V1-1,BOUTON_V2-1,BOUTON_V3-1};
constexpr uint8_t QR_ENABLED_MASK=(ACTIVER_QR_GAUCHE?1:0)|(ACTIVER_QR_DROITE?2:0)|(ACTIVER_QR_AVANT?4:0)|(ACTIVER_QR_ARRIERE?8:0);
constexpr uint32_t SCAN_GUARD_MS=ACTIVER_GARDE_QR?QR_GARDE_APRES_COLIS:0;
static_assert(MAX_COLIS>0,"MAX_COLIS doit etre positif");
static_assert(OLED_LIGNES>=1 && OLED_LIGNES<=4,"OLED_LIGNES : 1 a 4");
static_assert(BOUTON_V1>=1 && BOUTON_V1<=3 && BOUTON_V2>=1 && BOUTON_V2<=3 && BOUTON_V3>=1 && BOUTON_V3<=3,"Boutons : 1 a 3");
static_assert(BOUTON_V1!=BOUTON_V2 && BOUTON_V1!=BOUTON_V3 && BOUTON_V2!=BOUTON_V3,"Boutons distincts");
static_assert((ACTION_QR_GAUCHE|ACTION_QR_DROITE|ACTION_QR_AVANT|ACTION_QR_ARRIERE|ACTION_QR_INCONNU)<=7,"Action QR invalide");
static_assert(QR_OCTETS_PAR_BOUCLE>0 && I2C_INTERVALLE>0 && I2C_TIMEOUT_SESSION>0 && QR_TIMEOUT>0,"Temporisation ou budget invalide");

enum Face : uint8_t { AUCUNE=0, GAUCHE=1, DROITE=2, AVANT=3, ARRIERE=4 };
inline uint8_t faceBit(uint8_t f) { return f>=1 && f<=4 ? uint8_t(1u<<(f-1)) : 0; }
inline uint32_t read32(const uint8_t *p) {
    return uint32_t(p[0]) | (uint32_t(p[1])<<8) | (uint32_t(p[2])<<16) | (uint32_t(p[3])<<24);
}
inline void write32(uint8_t *p, uint32_t v) {
    for (uint8_t i=0;i<4;i++) p[i]=uint8_t(v>>(8*i));
}
// On conserve le principe de delimitation UART du code d'origine.
// Ne pas filtrer globalement pendant 1 s : deux colis peuvent avoir la meme face.
struct QRState { bool receiving=false; uint32_t lastByteMs=0; };
inline void clearQR(HardwareSerial &uart, QRState &s) {
    s=QRState{};
    int n=uart.available();
    while(n-->0) uart.read();
}
template<class Handler>
void pollQR(HardwareSerial &uart, QRState &s, Face face, Handler handler) {
    // Budget par boucle : ne pas monopoliser le processeur.
    for (unsigned i=0;i<QR_OCTETS_PAR_BOUCLE && uart.available()>0;i++) {
        int v=uart.read(); if(v<0) break;
        uint8_t ch=uint8_t(v);
        if(ch=='\r' || ch=='\n' || ch==0x03) {
            if(s.receiving) { s.receiving=false; handler(face); }
        } else if(ch==0x02) s.receiving=false;
        else if(ch>=0x20 && ch!=0x7F) { s.receiving=true; s.lastByteMs=millis(); }
    }
    if(s.receiving && uart.available()==0 && millis()-s.lastByteMs>=QR_FIN_TRAME) {
        s.receiving=false; handler(face);
    }
}

HardwareSerial uartQR1(1), uartQR2(2);
U8G2_SH1107_PIMORONI_128X128_F_HW_I2C oled(U8G2_R0,U8X8_PIN_NONE,OLED_SCL,OLED_SDA);
QRState state1,state2;

// Chaque colis garde son masque de faces, son passage a CHAQUE station,
// y compris celles qui ne doivent faire aucune rotation.
struct Parcel {
    uint32_t id=0;
    uint8_t faces=0, actions=0, arrived=0, done=0;
    bool closed=false, started=false;
};
Parcel parcels[MAX_COLIS];
uint8_t parcelCount=0;
uint32_t nextId=0, processed=0, unknownCount=0;
uint32_t scanId=0, scanStarted=0, scanClearAt=0;
bool scanCleared=false;

struct Sensor {
    bool raw=false, present=false, rise=false, fall=false;
    uint32_t changed=0;
};
Sensor sensors[4];
struct Station {
    uint32_t id=0, assignedAt=0, arrivedAt=0;
    bool occupied=false;
};
Station stations[3];
bool relayActive[3]={false,false,false}; // commande demandee, PAS retour physique
uint32_t relayChanged[3]={};

Mode mode=MODE_DEMARRAGE;
bool isAuto() { return mode==AUTO || mode==AUTO_MIXTE; }
const char *fault=nullptr;
Face lastFace=AUCUNE;
bool displayDirty=true;
uint32_t lastDraw=0;
bool linkGood=false, everLinked=false, linkInit=false;
uint8_t buttons=0;
// B4 : un seul changement de mode par appui. Les boutons manuels
// deja maintenus au changement de mode doivent etre relaches puis reappuyes.
uint8_t manualBlocked=7;
bool b4Armed=false;
uint32_t lastLinkPoll=0;
uint32_t wantedSession=0, echoedSession=0, sessionSentAt=0, lastPacketAt=0;
bool sessionPending=true, slaveBusy=false, slaveCounterKnown=false;
uint16_t slaveCounter=0;

const char* shortFace(uint8_t m) {
    switch(m) { case 1:return "GCH"; case 2:return "DRT"; case 4:return "AVT";
    case 8:return "ARR"; case 0:return "INC"; default:return "AMB"; }
}
const char* actionText(uint8_t a) {
    switch(a) { case 1:return "V1"; case 2:return "V2"; case 3:return "V1 -> V2"; case 4:return "V3";
        case 5:return "V1+V3"; case 6:return "V2+V3"; case 7:return "V1+V2+V3"; default:return "---"; }
}
uint8_t actionsFor(uint8_t faces) {
    switch(faces) { case 1:return ACTION_QR_GAUCHE; case 2:return ACTION_QR_DROITE;
        case 4:return ACTION_QR_AVANT; case 8:return ACTION_QR_ARRIERE; case 0:return ACTION_QR_INCONNU; default:return AUCUNE_ACTION; }
}
bool ambiguous(uint8_t m) { return m && (m & (m-1)); }
Parcel* findParcel(uint32_t id) {
    for(uint8_t i=0;i<parcelCount;i++) if(parcels[i].id==id) return &parcels[i];
    return nullptr;
}
Parcel* nextFor(uint8_t s) {
    for(uint8_t i=0;i<parcelCount;i++) if(!(parcels[i].done & (1u<<s))) return &parcels[i];
    return nullptr;
}
void setRelay(uint8_t i, bool on) {
    if(relayActive[i]==on) return;
    relayActive[i]=on; relayChanged[i]=millis();
    digitalWrite(RELAY_PINS[i],ACTIVER_VERINS && on ? RELAY_ON : RELAY_OFF);
    if(DEBUG_SERIAL) Serial.printf("[%s] V%u %s\n",ACTIVER_VERINS?"RELAIS":"SIMU",i+1,on?"ON":"OFF");
    displayDirty=true;
}
void allOff() { for(uint8_t i=0;i<3;i++) setRelay(i,false); }
void fail(const char* reason) {
    if(fault) return;
    fault=reason; allOff(); manualBlocked=7;
    displayDirty=true; Serial.printf("[DEFAUT] %s ; commandes OFF (pas un arret de securite)\n",reason);
}
uint8_t presenceLevel(uint8_t i) {
    TypeCapteur type=(mode==AUTO_MIXTE?CAPTEURS_MIXTE[i]:CAPTEURS_AUTO[i]);
    return type==IR?DETECTION_IR:DETECTION_LASER;
}
bool readPresence(uint8_t i) { return digitalRead(SENSOR_PINS[i])==presenceLevel(i); }
void pollSensors() {
    uint32_t now=millis();
    for(uint8_t i=0;i<4;i++) {
        auto &s=sensors[i]; s.rise=s.fall=false;
        bool raw=readPresence(i); // logique interne : true/HIGH = presence
        if(raw!=s.raw) { s.raw=raw; s.changed=now; if(mode==DIAGNOSTIC) displayDirty=true; }
        if(raw!=s.present && (!FILTRER_CAPTEURS || now-s.changed>=(raw?SENSOR_ON_MS[i]:SENSOR_OFF_MS[i]))) {
            s.present=raw; s.rise=raw; s.fall=!raw;
            if(mode==DIAGNOSTIC) displayDirty=true;
            if(DEBUG_SERIAL) Serial.printf("[S%u] %s\n",i,raw?"MONTEE - colis":"DESCENTE - libre");
        }
    }
}
bool sendSession(uint32_t id) {
    wantedSession=id; sessionPending=true; sessionSentAt=millis();
    if(!linkInit) return false;
    uint8_t p[5]={CMD_SESSION}; write32(p+1,id);
    Wire1.beginTransmission(SLAVE_ADDR); Wire1.write(p,sizeof(p));
    return Wire1.endTransmission()==0;
}
void addFaces(uint8_t bits) {
    bits &= QR_ENABLED_MASK;
    if(!bits || !isAuto() || fault || !scanId) return;
    Parcel *p=findParcel(scanId); if(!p) { fail("Scan sans colis"); return; }
    uint8_t combined=p->faces|bits;
    if(combined==p->faces) return; // lectures repetees sans effet
    p->faces=combined; p->actions=actionsFor(combined); displayDirty=true;
    if(DEBUG_SERIAL) Serial.printf("[COLIS %lu] QR=%s, action=%s\n",(unsigned long)p->id,shortFace(combined),actionText(p->actions));
    if(ambiguous(combined)) fail("QR ambigu");
}
void qrLocal(Face f) {
    if(!(QR_ENABLED_MASK & faceBit(f))) return;
    if(mode==MANUAL && !fault) { lastFace=f; displayDirty=true; }
    else addFaces(faceBit(f));
}
void pollSlave() {
    uint32_t now=millis();
    if(!linkInit || now-lastLinkPoll<I2C_INTERVALLE) return;
    lastLinkPoll=now;
    uint8_t p[PACKET_SIZE]={};
    size_t n=Wire1.requestFrom(SLAVE_ADDR,PACKET_SIZE);
    if(n==PACKET_SIZE) for(uint8_t i=0;i<PACKET_SIZE;i++) p[i]=uint8_t(Wire1.read());
    while(Wire1.available()) Wire1.read();
    if(n!=PACKET_SIZE || p[0]!=SIGNATURE || p[1]!=VERSION || (p[6]&0xF3) ||
       (p[7]!=0 && p[7]!=AVANT && p[7]!=ARRIERE) || (p[10]&0xF0) || p[11]>1) {
        linkGood=false; buttons=0; allOff(); manualBlocked=7; b4Armed=false;
        if(everLinked || isAuto()) fail("Liaison I2C");
        return;
    }
    bool first=!everLinked; everLinked=true; linkGood=true; lastPacketAt=millis();
    echoedSession=read32(p+2); slaveBusy=p[11]!=0; buttons=p[10];
    uint16_t c=uint16_t(p[8])|(uint16_t(p[9])<<8);
    bool newQR=slaveCounterKnown && c!=slaveCounter;
    slaveCounterKnown=true; slaveCounter=c;
    if(first) { // synchronisation au demarrage, meme si l'esclave n'a pas redemarre
        if(!sendSession(0)) fail("Sync I2C");
        displayDirty=true; return;
    }
    if(sessionPending && echoedSession==wantedSession) { sessionPending=false; displayDirty=true; }
    if(!fault && !sessionPending && echoedSession!=wantedSession) { fail("Session I2C"); return; }
    if(mode==MANUAL && !fault && newQR && (QR_ENABLED_MASK & faceBit(p[7]))) { lastFace=Face(p[7]); displayDirty=true; }
    if(isAuto() && !fault && scanId && !sessionPending && echoedSession==scanId) addFaces(p[6]);
}
void beginScan() {
    if(scanId || sessionPending) { fail("Colis trop proches"); return; }
    if(parcelCount==MAX_COLIS) { fail("File pleine"); return; }
    if(++nextId==0) ++nextId;
    Parcel p; p.id=nextId; parcels[parcelCount++]=p;
    scanId=p.id; scanStarted=millis(); scanCleared=false;
    clearQR(uartQR1,state1); clearQR(uartQR2,state2);
    if(!sendSession(scanId)) { fail("Armement QR I2C"); return; }
    if(DEBUG_SERIAL) Serial.printf("[COLIS %lu] entree S0\n",(unsigned long)scanId);
    displayDirty=true;
}
void scanEdges() {
    if(sensors[0].rise) beginScan();
    if(sensors[0].fall && scanId) { scanCleared=true; scanClearAt=millis(); }
}
void finishScanIfReady() {
    if(!scanId) return;
    uint32_t now=millis();
    if(now-scanStarted>QR_TIMEOUT) { fail("Scan trop long"); return; }
    if(!scanCleared || now-scanClearAt<SCAN_GUARD_MS || sessionPending || slaveBusy ||
       (ACTIVER_QR_GAUCHE && state1.receiving) || (ACTIVER_QR_DROITE && state2.receiving) || now-lastPacketAt>I2C_INTERVALLE+5 ||
       int32_t(lastPacketAt-(scanClearAt+SCAN_GUARD_MS))<0) return;
    Parcel *p=findParcel(scanId); if(!p) { fail("Fin scan invalide"); return; }
    // La fenetre doit inclure physiquement les quatre zones de lecture.
    p->closed=true;
    if(!p->faces) { unknownCount++; p->actions=actionsFor(0); if(DEBUG_SERIAL) Serial.printf("[COLIS %lu] QR inconnu - action=%s\n",(unsigned long)p->id,actionText(p->actions)); }
    scanId=0; scanCleared=false; displayDirty=true;
}

// Chaque station prepare le PREMIER colis n'ayant pas encore franchi CETTE station.
// Les stations sont independantes : un colis suivant ne remplace jamais celui en cours.
void prepareStations() {
    for(uint8_t i=0;i<3 && !fault;i++) {
        auto &s=stations[i];
        if(s.id || s.occupied) continue;
        Parcel *p=nextFor(i);
        if(!p || (!p->faces && !p->closed)) { setRelay(i,false); continue; }
        if(sensors[i+1].present || sensors[i+1].raw) { fail("Zone non libre"); return; }
        s.id=p->id; s.assignedAt=millis();
        setRelay(i,(p->actions&(1u<<i))!=0);
        p->started=true; displayDirty=true;
        if(DEBUG_SERIAL) Serial.printf("[S%u] prepare colis %lu\n",i+1,(unsigned long)p->id);
    }
}
void stationEdges() {
    uint32_t now=millis();
    for(uint8_t i=0;i<3 && !fault;i++) {
        auto &s=stations[i]; auto &sensor=sensors[i+1];
        uint8_t bit=uint8_t(1u<<i);
        if(sensor.rise) {
            Parcel *p=findParcel(s.id);
            if(!p || s.occupied || !p->closed || (p->done & bit)) { fail("Colis non prepare"); return; }
            // Hypothese : zones mecaniques successives, non chevauchantes pour un meme colis.
            uint8_t previous=uint8_t(bit-1);
            if((p->done & previous)!=previous) { fail("Ordre stations"); return; }
            uint32_t settle=relayActive[i]?SETTLE_OUT_MS[i]:SETTLE_IN_MS[i];
            // Le debut BRUT de presence doit etre posterieur au temps de repositionnement.
            if(VERIFIER_TEMPS_VERINS && int32_t(sensor.changed-relayChanged[i])<int32_t(settle)) { fail("Verin pas pret"); return; }
            s.occupied=true; s.arrivedAt=now; p->arrived|=bit; p->started=true;
            displayDirty=true;
        }
        if(sensor.fall) {
            Parcel *p=findParcel(s.id);
            if(!s.occupied || !p) { fail("Depart inattendu"); return; }
            // Front descendant LOGIQUE, filtre : zone optique liberee.
            // La position du capteur doit etre validee pour assurer le degagement MECANIQUE.
            p->done|=bit;
            if(DEBUG_SERIAL) Serial.printf("[S%u] colis %lu passe (angle non mesure)\n",i+1,(unsigned long)p->id);
            s=Station{}; displayDirty=true;
        }
        if(s.id && !s.occupied && now-s.assignedAt>TEMPS_MAX_ATTENTE_STATION) { fail("Attente station"); return; }
        if(s.occupied && now-s.arrivedAt>TEMPS_MAX_COLIS_BLOQUE) { fail("Colis bloque"); return; }
    }
}
void retireCompleted() {
    while(parcelCount && parcels[0].done==7) {
        if(!parcels[0].closed) { fail("Scan incomplet"); return; }
        processed++;
        if(DEBUG_SERIAL) Serial.printf("[COLIS %lu] S3 liberee, total=%lu (orientation non verifiee)\n",(unsigned long)parcels[0].id,(unsigned long)processed);
        for(uint8_t i=1;i<parcelCount;i++) parcels[i-1]=parcels[i];
        parcels[--parcelCount]=Parcel{}; displayDirty=true;
    }
}
void resetTracking() {
    parcelCount=0; scanId=0; scanCleared=false;
    for(auto &s:stations) s=Station{};
    clearQR(uartQR1,state1); clearQR(uartQR2,state2);
}
void switchMode() {
    // Aucun verrou de changement de mode : l'operateur vide le convoyeur
    // et verifie les mecanismes avant de repasser en automatique.
    // OFF = bobines non alimentees, pas un arret de securite pneumatique.
    allOff();
    resetTracking();
    fault=nullptr;
    lastFace=AUCUNE;
    manualBlocked=buttons & 7u;
    // B4 : MANUEL -> AUTO LASER -> DIAGNOSTIC -> AUTO MIXTE -> MANUEL.
    switch(mode) {
        case MANUAL: mode=AUTO; break;
        case AUTO: mode=DIAGNOSTIC; break;
        case DIAGNOSTIC: mode=AUTO_MIXTE; break;
        default: mode=MANUAL; break;
    }
    // Reinitialiser les etats filtres avec la nouvelle polarite, sans faux front.
    for(uint8_t i=0;i<4;i++) {
        sensors[i].raw=sensors[i].present=readPresence(i);
        sensors[i].rise=sensors[i].fall=false;
        sensors[i].changed=millis();
    }
    // Le compteur des colis termines et leurs numeros restent conserves.
    if(DEBUG_SERIAL) Serial.println(mode==AUTO?"[MODE] AUTO LASER":mode==AUTO_MIXTE?"[MODE] AUTO MIXTE":mode==DIAGNOSTIC?"[MODE] DIAGNOSTIC LASER":"[MODE] MANUEL");
    displayDirty=true;
    // Resynchroniser les lecteurs distants sans condition prealable sur B4.
    if(!sendSession(0)) fail("Sync I2C");
}
void handleButtons() {
    if(!linkGood) return; // aucune information fiable sur les boutons sans I2C
    bool b4=(buttons&8u)!=0;
    if(!b4) b4Armed=true;
    else if(b4Armed) {
        b4Armed=false;
        switchMode();
        return; // conserver les trois relais OFF durant la transition
    }
    if(mode==DIAGNOSTIC) { allOff(); return; }
    if(fault || mode!=MANUAL) return;
    // Un bouton maintenu lors de la transition ne commande rien avant relachement.
    manualBlocked &= buttons & 7u;
    uint8_t activeButtons=buttons & uint8_t(~manualBlocked) & 7u;
    for(uint8_t i=0;i<3;i++) setRelay(i,(activeButtons&(1u<<MANUAL_BUTTON_BITS[i]))!=0);
}

// ============================================================
// OLED 128 x 128 : manuel identique au dessin d'origine, sans relais.
// Auto : 4 lignes maximum, tableau QR / Action / Etat.
// ============================================================
void centerText(int y,const char* text) { oled.drawStr((128-int(oled.getStrWidth(text)))/2,y,text); }
void drawFaceBox(int x,int y,int w,int h,const char* label,Face f) {
    bool selected=lastFace==f;
    oled.setDrawColor(1);
    if(selected) oled.drawBox(x,y,w,h); else oled.drawFrame(x,y,w,h);
    oled.setFont(u8g2_font_5x7_tr); oled.setDrawColor(selected?0:1);
    oled.drawStr(x+(w-int(oled.getStrWidth(label)))/2,y+(h+6)/2,label); oled.setDrawColor(1);
}
void drawManual() {
    oled.setFont(u8g2_font_6x10_tf); centerText(12,"POSITION QR"); oled.drawHLine(0,17,128);
    oled.drawFrame(40,49,48,38); oled.drawStr(49,71,"COLIS");
    oled.drawVLine(64,44,5); oled.drawVLine(64,87,5); oled.drawHLine(37,67,3); oled.drawHLine(88,67,3);
    drawFaceBox(44,29,40,15,"AVANT",AVANT); drawFaceBox(34,92,60,15,"ARRIERE",ARRIERE);
    drawFaceBox(2,60,35,15,"GCH",GAUCHE); drawFaceBox(91,60,35,15,"DRT",DROITE);
    oled.drawHLine(0,110,128); oled.setFont(u8g2_font_6x10_tf); centerText(123,"MODE MANUEL");
}
void drawAuto() {
    oled.setFont(u8g2_font_9x15B_tr); centerText(15,mode==AUTO_MIXTE?"AUTO MIXTE":"AUTO LASER"); oled.drawHLine(3,20,122);
    char line[32]; oled.setFont(u8g2_font_5x7_tr);
    snprintf(line,sizeof(line),"Colis traites : %lu",(unsigned long)processed); centerText(35,line);
    oled.drawHLine(3,42,122);
    oled.drawStr(1,53,"#"); oled.drawStr(22,53,"QR"); oled.drawStr(42,53,"Action"); oled.drawStr(88,53,"Etat");
    oled.drawHLine(3,57,122);
    for(uint8_t i=0;i<parcelCount && i<OLED_LIGNES;i++) {
        const auto &p=parcels[i]; int y=69+i*14;
        oled.setFont(u8g2_font_4x6_tr);
        snprintf(line,sizeof(line),"#%02lu",(unsigned long)(p.id%10000)); oled.drawStr(0,y,line);
        oled.setFont(u8g2_font_5x7_tr);
        oled.drawStr(22,y,(!p.faces && !p.closed)?"...":shortFace(p.faces));
        if(p.actions==7) oled.setFont(u8g2_font_4x6_tr);
        oled.drawStr(42,y,actionText(p.actions)); oled.setFont(u8g2_font_5x7_tr);
        oled.drawStr(88,y,p.started?"En cours":"A venir");
        if(i<OLED_LIGNES-1) oled.drawHLine(3,y+4,122);
    }
}
// Page 3 : diagnostic des quatre lasers, sans commander les actionneurs.
// ETAT = presence filtree utilisee par le suivi automatique.
// OUT = niveau electrique brut, avant inversion et filtrage.
void drawDiagnostic() {
    oled.setFont(u8g2_font_9x15B_tr); centerText(15,(CAPTEURS_AUTO[0]==LASER && CAPTEURS_AUTO[1]==LASER && CAPTEURS_AUTO[2]==LASER && CAPTEURS_AUTO[3]==LASER)?"CAPTEURS LASER":"CAPTEURS");
    oled.drawHLine(0,20,128);
    oled.setFont(u8g2_font_5x7_tr);
    oled.drawStr(1,32,"CAPTEUR"); oled.drawStr(48,32,"GPIO");
    oled.drawStr(70,32,"ETAT"); oled.drawStr(108,32,"OUT");
    oled.drawHLine(0,37,128);
    const char* labels[4]={"S0 PORT","S1 V1","S2 V2","S3 V3"};
    for(uint8_t i=0;i<4;i++) {
        int y=50+16*i;
        char pin[4]; snprintf(pin,sizeof(pin),"%u",unsigned(SENSOR_PINS[i]));
        oled.drawStr(1,y,labels[i]); oled.drawStr(48,y,pin);
        oled.drawStr(70,y,sensors[i].present?"DETECTE":"LIBRE");
        bool levelHigh=digitalRead(SENSOR_PINS[i])==HIGH;
        oled.drawStr(108,y,levelHigh?"HIGH":"LOW");
        oled.drawHLine(0,y+5,128);
    }
    if(!linkGood || fault) centerText(114,"DEFAUT / RELAIS OFF");
    else centerText(114,"RELAIS OFF");
    centerText(125,linkGood?"B4 : AUTO MIXTE":"I2C indisponible");
}
void drawDisplay() {
    if(!ACTIVER_OLED) return;
    oled.clearBuffer(); oled.setDrawColor(1);
    if(mode==DIAGNOSTIC) drawDiagnostic();
    else if(fault || !linkGood || (sessionPending && mode==MANUAL)) {
        oled.setFont(u8g2_font_6x10_tf); centerText(17,fault?"DEFAUT":"ATTENTE I2C");
        oled.drawHLine(0,24,128); oled.setFont(u8g2_font_5x7_tr);
        if(fault) { centerText(47,fault); centerText(75,"Vider le convoyeur"); centerText(90,"B4 : changer mode"); }
    } else if(mode==MANUAL) drawManual(); else drawAuto();
    oled.sendBuffer(); displayDirty=false; lastDraw=millis();
}
void setup() {
    Serial.begin(SERIAL_BAUDRATE);
    for(uint8_t i=0;i<3;i++) {
        digitalWrite(RELAY_PINS[i],RELAY_OFF); pinMode(RELAY_PINS[i],OUTPUT);
        digitalWrite(RELAY_PINS[i],RELAY_OFF); relayChanged[i]=millis();
    }
    // GPIO4 = ancien R4, non utilise ; le garder inactif si le module est encore cable.
    digitalWrite(PIN_RELAIS_INUTILISE,RELAY_OFF); pinMode(PIN_RELAIS_INUTILISE,OUTPUT); digitalWrite(PIN_RELAIS_INUTILISE,RELAY_OFF);
    for(uint8_t i=0;i<4;i++) {
        pinMode(SENSOR_PINS[i],INPUT_PULLUP); sensors[i].raw=sensors[i].present=readPresence(i); sensors[i].changed=millis();
    }
    uartQR1.begin(QR_BAUDRATE,SERIAL_8N1,QR_GAUCHE_RX,QR_GAUCHE_TX); uartQR2.begin(QR_BAUDRATE,SERIAL_8N1,QR_DROITE_RX,QR_DROITE_TX);
    if(ACTIVER_OLED) { oled.begin(); oled.setBusClock(OLED_FREQUENCE_I2C); }
    linkInit=Wire1.begin(LINK_SDA,LINK_SCL,I2C_FREQUENCE); Wire1.setTimeOut(I2C_TIMEOUT_BUS);
    Serial.println(ACTIVER_VERINS?"[BOOT] COMMANDES PHYSIQUES AUTORISEES":"[BOOT] SIMULATION - relais physiques OFF");
    if(!linkInit) fail("Init I2C");
    drawDisplay();
}
void loop() {
    pollSensors();
    // S0 ouvre la fenetre avant de lire les QR ; aucun QR seul ne cree de colis.
    if(isAuto() && !fault) scanEdges();
    pollQR(uartQR1,state1,GAUCHE,qrLocal); pollQR(uartQR2,state2,DROITE,qrLocal);
    pollSlave();
    handleButtons();
    if(!fault && everLinked && sessionPending && millis()-sessionSentAt>I2C_TIMEOUT_SESSION) fail("Sync QR trop longue");
    if(isAuto() && !fault) {
        finishScanIfReady();
        if(!fault) stationEdges();
        if(!fault) retireCompleted();
        if(!fault) prepareStations();
    }
    if(ACTIVER_OLED && displayDirty && millis()-lastDraw>=OLED_RAFRAICHISSEMENT) drawDisplay();
    delay(1);
}

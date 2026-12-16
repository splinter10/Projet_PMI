#include <Arduino.h>
#include <Wire.h>

// Noms utilises dans les reglages : NE PAS MODIFIER ces deux lignes.
enum Face : uint8_t { AUCUNE=0, GAUCHE=1, DROITE=2, AVANT=3, ARRIERE=4 };
constexpr uint8_t AUCUN_VERIN=0, V1=1, V2=2, V3=4;

// ####################################################################
// ##                REGLAGES : TOUT SE MODIFIE ICI                  ##
// ##  Modifier la valeur apres le "=", puis reteleverser le code.   ##
// ##  Temps en millisecondes : 1000 = 1 seconde.                    ##
// ####################################################################

// ---------- 1. FONCTIONNEMENT GENERAL ----------

// Commande reelle des verins.
//   true  = les relais commandent les verins
//   false = simulation : relais toujours OFF, messages dans le moniteur serie
constexpr bool ACTIVER_VERINS = true;

// Deux faces differentes lues sur le meme colis (QR ambigu).
//   true  = defaut, tout s'arrete
//   false = le colis passe sans rotation
constexpr bool ARRET_SI_QR_AMBIGU = true;

// Aucun QR lu sur le colis (QR inconnu).
//   true  = defaut, tout s'arrete
//   false = le colis passe sans rotation
constexpr bool ARRET_SI_QR_INCONNU = false;

// Nombre maximal de colis suivis en meme temps sur le convoyeur.
//   Valeurs possibles : 1 a 255. Au-dela du maximum : defaut "File pleine".
constexpr uint8_t NB_MAX_COLIS = 16;

// ---------- 2. VERINS A ACTIVER SELON LA FACE DU QR ----------
// Valeurs possibles :
//   AUCUN_VERIN    V1         V2         V3
//   V1 | V2        V1 | V3    V2 | V3    V1 | V2 | V3
// Le signe | veut dire "et". Exemple : V1 | V2 = verin 1 et verin 2.
// Le colis passe toujours dans l'ordre V1, puis V2, puis V3.
// Le texte "Action" de l'ecran suit automatiquement.
constexpr uint8_t ACTION_GAUCHE  = V1;
constexpr uint8_t ACTION_DROITE  = V3;
constexpr uint8_t ACTION_AVANT   = AUCUN_VERIN;
constexpr uint8_t ACTION_ARRIERE = V1 | V2;

// ---------- 3. TEMPS DES VERINS { V1, V2, V3 } ----------
// A MESURER SUR LE BANC : aucun capteur ne confirme la position des verins.
// Si un colis arrive avant la fin de ce temps : defaut "Verin pas pret".
// Ces temps ne changent pas la vitesse du verin.
//   Exemple : { 500, 800, 500 } = 0,8 s pour V2
constexpr uint32_t TEMPS_SORTIE_MS[3]  = { 500, 500, 500 };
constexpr uint32_t TEMPS_RENTREE_MS[3] = { 500, 500, 500 };

// ---------- 4. TEMPS DES CAPTEURS ET DES COLIS ----------

// Duree de presence continue avant de valider un colis.
//   Augmenter si fausses detections ; diminuer si colis rapides non vus.
constexpr uint32_t FILTRE_DETECTION_MS = 25;

// Duree d'absence continue avant de valider la zone libre.
//   Augmenter si un colis est compte deux fois ; diminuer si colis rapproches.
constexpr uint32_t FILTRE_LIBERATION_MS = 200;

// Attente apres la liberation de S0, pour recevoir les derniers QR.
constexpr uint32_t SCAN_ATTENTE_FIN_MS = 150;

// Duree maximale d'un scan. Depassement : defaut "Scan trop long".
constexpr uint32_t SCAN_MAX_MS = 8000;

// Temps maximal pour qu'un colis atteigne une station preparee.
//   Depassement : defaut "Attente station".
constexpr uint32_t ATTENTE_STATION_MAX_MS = 30000;

// Temps maximal d'un colis devant le capteur d'une station.
//   Depassement : defaut "Colis bloque".
constexpr uint32_t COLIS_BLOQUE_MS = 10000;

// ---------- 5. LOGIQUE ELECTRIQUE ----------
// Valeurs possibles : LOW ou HIGH

// Niveau des capteurs laser quand un colis est present.
//   A inverser si l'ecran DIAGNOSTIC affiche DETECTE sans colis.
constexpr uint8_t LASER_NIVEAU_ACTIF = HIGH;

// Niveau du capteur IR (S0 en mode AUTO MIXTE) quand un colis est present.
constexpr uint8_t IR_NIVEAU_ACTIF = LOW;

// Niveau qui active un relais. Le niveau OFF est calcule automatiquement.
//   LOW = module relais actif a l'etat bas ; HIGH = actif a l'etat haut
//   ATTENTION : une mauvaise valeur active les verins des le demarrage.
constexpr uint8_t RELAIS_ON = LOW;

// ---------- 6. BOUTONS DU MODE MANUEL ----------
// Valeurs possibles : 1, 2 ou 3 (bouton B1, B2 ou B3), tous differents.
// B4 est reserve au changement de mode.
constexpr uint8_t BOUTON_V1 = 3;
constexpr uint8_t BOUTON_V2 = 2;
constexpr uint8_t BOUTON_V3 = 1;

// ---------- 7. BROCHES (numeros GPIO) ----------
// Modifier seulement si le cablage change. Ne jamais utiliser deux fois
// la meme broche.
constexpr uint8_t PIN_RELAIS[3]   = { 7, 6, 5 };          // V1, V2, V3
constexpr uint8_t PIN_CAPTEURS[4] = { 12, 13, 14, 21 };   // S0, S1, S2, S3

// Ancien relais R4, garde inactif. Mettre -1 si la broche n'est plus cablee.
constexpr int8_t PIN_ANCIEN_R4 = 4;

constexpr uint8_t PIN_QR1_RX = 15, PIN_QR1_TX = 16;       // lecteur QR 1
constexpr uint8_t PIN_QR2_RX = 17, PIN_QR2_TX = 18;       // lecteur QR 2
constexpr uint8_t PIN_I2C_SDA = 10, PIN_I2C_SCL = 11;     // liaison esclave
constexpr uint8_t PIN_OLED_SDA = 8, PIN_OLED_SCL = 9;     // ecran OLED

// ---------- 8. LECTEURS QR ----------

// Face lue par chaque lecteur. Valeurs possibles : GAUCHE ou DROITE.
//   A echanger si gauche et droite sont inversees.
//   AVANT et ARRIERE sont lues par l'esclave.
constexpr Face FACE_QR1 = GAUCHE;
constexpr Face FACE_QR2 = DROITE;

// Vitesse des lecteurs QR. Doit etre identique au reglage des lecteurs.
//   Valeurs courantes : 9600, 19200, 38400, 57600, 115200
constexpr uint32_t VITESSE_QR = 9600;

// Silence qui marque la fin d'un QR, si le lecteur n'envoie pas de fin de ligne.
constexpr uint32_t QR_SILENCE_MS = 80;

// ---------- 9. COMMUNICATION ET AFFICHAGE ----------

// Adresse I2C de l'esclave. Doit etre identique dans le code esclave.
constexpr uint8_t ADRESSE_ESCLAVE = 0x42;

// Vitesse I2C avec l'esclave. Valeurs courantes : 100000 ou 400000
//   Garder 100000 si les fils sont longs.
constexpr uint32_t VITESSE_I2C = 100000;

// Intervalle entre deux lectures de l'esclave (boutons et QR distants).
constexpr uint32_t LECTURE_ESCLAVE_MS = 30;

// Temps maximal de confirmation de l'esclave.
//   Depassement : defaut "Sync QR trop longue".
//   Garder nettement plus grand que LECTURE_ESCLAVE_MS.
constexpr uint32_t REPONSE_ESCLAVE_MAX_MS = 300;

// Vitesse du moniteur serie. Mettre la meme valeur dans le moniteur.
constexpr uint32_t VITESSE_SERIAL = 115200;

// Temps minimal entre deux mises a jour de l'ecran.
constexpr uint32_t RAFRAICHISSEMENT_OLED_MS = 80;

// ####################################################################
// ##            FIN DES REGLAGES : NE RIEN MODIFIER DESSOUS         ##
// ####################################################################

// Valeurs calculees et verification des reglages a la compilation.
constexpr uint8_t RELAIS_OFF = RELAIS_ON==LOW ? HIGH : LOW;
// Indices des boutons pour V1, V2, V3.
constexpr uint8_t MANUAL_BUTTON_BITS[3]={BOUTON_V1-1,BOUTON_V2-1,BOUTON_V3-1};
static_assert(NB_MAX_COLIS>=1,"NB_MAX_COLIS doit valoir au moins 1");
static_assert((ACTION_GAUCHE|ACTION_DROITE|ACTION_AVANT|ACTION_ARRIERE)<=7,"ACTION_... : utiliser seulement V1, V2, V3 ou AUCUN_VERIN");
static_assert(BOUTON_V1>=1 && BOUTON_V1<=3 && BOUTON_V2>=1 && BOUTON_V2<=3 && BOUTON_V3>=1 && BOUTON_V3<=3,"BOUTON_V... doit valoir 1, 2 ou 3");
static_assert(BOUTON_V1!=BOUTON_V2 && BOUTON_V1!=BOUTON_V3 && BOUTON_V2!=BOUTON_V3,"Deux verins utilisent le meme bouton");
static_assert((FACE_QR1==GAUCHE && FACE_QR2==DROITE) || (FACE_QR1==DROITE && FACE_QR2==GAUCHE),"FACE_QR1 et FACE_QR2 : une GAUCHE et une DROITE");

// Protocole V2 inchange : compatible avec le dernier programme esclave.
constexpr uint8_t SIGNATURE = 0xA5, VERSION = 2, CMD_SESSION = 0xC1;
constexpr uint8_t PACKET_SIZE = 12;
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
    for (unsigned i=0;i<256 && uart.available()>0;i++) {
        int v=uart.read(); if(v<0) break;
        uint8_t ch=uint8_t(v);
        if(ch=='\r' || ch=='\n' || ch==0x03) {
            if(s.receiving) { s.receiving=false; handler(face); }
        } else if(ch==0x02) s.receiving=false;
        else if(ch>=0x20 && ch!=0x7F) { s.receiving=true; s.lastByteMs=millis(); }
    }
    if(s.receiving && uart.available()==0 && millis()-s.lastByteMs>=QR_SILENCE_MS) {
        s.receiving=false; handler(face);
    }
}

#include <U8g2lib.h>
#include <cstdio>

constexpr uint8_t DISPLAY_ROWS=4; // maximum affichable sur l'ecran
HardwareSerial uartQR1(1), uartQR2(2);
U8G2_SH1107_PIMORONI_128X128_F_HW_I2C oled(U8G2_R0,U8X8_PIN_NONE,PIN_OLED_SCL,PIN_OLED_SDA);
QRState state1,state2;

// Chaque colis garde son masque de faces, son passage a CHAQUE station,
// y compris celles qui ne doivent faire aucune rotation.
struct Parcel {
    uint32_t id=0;
    uint8_t faces=0, actions=0, arrived=0, done=0;
    bool closed=false, started=false;
};
Parcel parcels[NB_MAX_COLIS];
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

enum Mode : uint8_t { MANUAL, AUTO, DIAGNOSTIC, AUTO_MIXTE };
Mode mode=MANUAL;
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
    case 5:return "V1 -> V3"; case 6:return "V2 -> V3"; case 7:return "V1+V2+V3"; default:return "---"; }
}
uint8_t actionsFor(uint8_t faces) {
    switch(faces) { case 1:return ACTION_GAUCHE; case 2:return ACTION_DROITE;
    case 4:return ACTION_AVANT; case 8:return ACTION_ARRIERE; default:return AUCUN_VERIN; }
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
    digitalWrite(PIN_RELAIS[i],ACTIVER_VERINS && on ? RELAIS_ON : RELAIS_OFF);
    Serial.printf("[%s] V%u %s\n",ACTIVER_VERINS?"RELAIS":"SIMU",i+1,on?"ON":"OFF");
    displayDirty=true;
}
void allOff() { for(uint8_t i=0;i<3;i++) setRelay(i,false); }
void fail(const char* reason) {
    if(fault) return;
    fault=reason; allOff(); manualBlocked=7;
    displayDirty=true; Serial.printf("[DEFAUT] %s ; commandes OFF (pas un arret de securite)\n",reason);
}
uint8_t presenceLevel(uint8_t i) {
    return (mode==AUTO_MIXTE && i==0) ? IR_NIVEAU_ACTIF : LASER_NIVEAU_ACTIF;
}
bool readPresence(uint8_t i) { return digitalRead(PIN_CAPTEURS[i])==presenceLevel(i); }
void pollSensors() {
    uint32_t now=millis();
    for(uint8_t i=0;i<4;i++) {
        auto &s=sensors[i]; s.rise=s.fall=false;
        bool raw=readPresence(i); // logique interne : true/HIGH = presence
        if(raw!=s.raw) { s.raw=raw; s.changed=now; if(mode==DIAGNOSTIC) displayDirty=true; }
        if(raw!=s.present && now-s.changed>=(raw?FILTRE_DETECTION_MS:FILTRE_LIBERATION_MS)) {
            s.present=raw; s.rise=raw; s.fall=!raw;
            if(mode==DIAGNOSTIC) displayDirty=true;
            Serial.printf("[S%u] %s\n",i,raw?"MONTEE - colis":"DESCENTE - libre");
        }
    }
}
bool sendSession(uint32_t id) {
    wantedSession=id; sessionPending=true; sessionSentAt=millis();
    if(!linkInit) return false;
    uint8_t p[5]={CMD_SESSION}; write32(p+1,id);
    Wire1.beginTransmission(ADRESSE_ESCLAVE); Wire1.write(p,sizeof(p));
    return Wire1.endTransmission()==0;
}
void addFaces(uint8_t bits) {
    if(!isAuto() || fault || !scanId) return;
    Parcel *p=findParcel(scanId); if(!p) { fail("Scan sans colis"); return; }
    uint8_t combined=p->faces|bits;
    if(combined==p->faces) return; // lectures repetees sans effet
    p->faces=combined; p->actions=actionsFor(combined); displayDirty=true;
    Serial.printf("[COLIS %lu] QR=%s, action=%s\n",(unsigned long)p->id,shortFace(combined),actionText(p->actions));
    if(ambiguous(combined)) {
        if(ARRET_SI_QR_AMBIGU) { fail("QR ambigu"); return; }
        // Une station a pu etre preparee avec la premiere face lue : annuler sa commande.
        for(uint8_t i=0;i<3;i++) if(stations[i].id==p->id && !stations[i].occupied) setRelay(i,false);
    }
}
void qrLocal(Face f) {
    if(mode==MANUAL && !fault) { lastFace=f; displayDirty=true; }
    else addFaces(faceBit(f));
}
void pollSlave() {
    uint32_t now=millis();
    if(!linkInit || now-lastLinkPoll<LECTURE_ESCLAVE_MS) return;
    lastLinkPoll=now;
    uint8_t p[PACKET_SIZE]={};
    size_t n=Wire1.requestFrom(ADRESSE_ESCLAVE,PACKET_SIZE);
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
    if(mode==MANUAL && !fault && newQR && p[7]) { lastFace=Face(p[7]); displayDirty=true; }
    if(isAuto() && !fault && scanId && !sessionPending && echoedSession==scanId) addFaces(p[6]);
}
void beginScan() {
    if(scanId || sessionPending) { fail("Colis trop proches"); return; }
    if(parcelCount==NB_MAX_COLIS) { fail("File pleine"); return; }
    if(++nextId==0) ++nextId;
    Parcel p; p.id=nextId; parcels[parcelCount++]=p;
    scanId=p.id; scanStarted=millis(); scanCleared=false;
    clearQR(uartQR1,state1); clearQR(uartQR2,state2);
    if(!sendSession(scanId)) { fail("Armement QR I2C"); return; }
    Serial.printf("[COLIS %lu] entree S0\n",(unsigned long)scanId); displayDirty=true;
}
void scanEdges() {
    if(sensors[0].rise) beginScan();
    if(sensors[0].fall && scanId) { scanCleared=true; scanClearAt=millis(); }
}
void finishScanIfReady() {
    if(!scanId) return;
    uint32_t now=millis();
    if(now-scanStarted>SCAN_MAX_MS) { fail("Scan trop long"); return; }
    if(!scanCleared || now-scanClearAt<SCAN_ATTENTE_FIN_MS || sessionPending || slaveBusy ||
       state1.receiving || state2.receiving || now-lastPacketAt>LECTURE_ESCLAVE_MS+5 ||
       int32_t(lastPacketAt-(scanClearAt+SCAN_ATTENTE_FIN_MS))<0) return;
    Parcel *p=findParcel(scanId); if(!p) { fail("Fin scan invalide"); return; }
    // La fenetre doit inclure physiquement les quatre zones de lecture.
    p->closed=true;
    if(!p->faces && ARRET_SI_QR_INCONNU) { unknownCount++; fail("QR inconnu"); return; }
    if(!p->faces) { unknownCount++; Serial.printf("[COLIS %lu] QR inconnu - passage sans rotation\n",(unsigned long)p->id); }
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
        Serial.printf("[S%u] prepare colis %lu\n",i+1,(unsigned long)p->id);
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
            uint32_t settle=relayActive[i]?TEMPS_SORTIE_MS[i]:TEMPS_RENTREE_MS[i];
            // Le debut BRUT de presence doit etre posterieur au temps de repositionnement.
            if(int32_t(sensor.changed-relayChanged[i])<int32_t(settle)) { fail("Verin pas pret"); return; }
            s.occupied=true; s.arrivedAt=now; p->arrived|=bit; p->started=true;
            displayDirty=true;
        }
        if(sensor.fall) {
            Parcel *p=findParcel(s.id);
            if(!s.occupied || !p) { fail("Depart inattendu"); return; }
            // Front descendant LOGIQUE, filtre : zone optique liberee.
            // La position du capteur doit etre validee pour assurer le degagement MECANIQUE.
            p->done|=bit;
            Serial.printf("[S%u] colis %lu passe (angle non mesure)\n",i+1,(unsigned long)p->id);
            s=Station{}; displayDirty=true;
        }
        if(s.id && !s.occupied && now-s.assignedAt>ATTENTE_STATION_MAX_MS) { fail("Attente station"); return; }
        if(s.occupied && now-s.arrivedAt>COLIS_BLOQUE_MS) { fail("Colis bloque"); return; }
    }
}
void retireCompleted() {
    while(parcelCount && parcels[0].done==7) {
        if(!parcels[0].closed) { fail("Scan incomplet"); return; }
        processed++;
        Serial.printf("[COLIS %lu] S3 liberee, total=%lu (orientation non verifiee)\n",(unsigned long)parcels[0].id,(unsigned long)processed);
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
    Serial.println(mode==AUTO?"[MODE] AUTO LASER":mode==AUTO_MIXTE?"[MODE] AUTO MIXTE":mode==DIAGNOSTIC?"[MODE] DIAGNOSTIC LASER":"[MODE] MANUEL");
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
    for(uint8_t i=0;i<parcelCount && i<DISPLAY_ROWS;i++) {
        const auto &p=parcels[i]; int y=69+i*14;
        oled.setFont(u8g2_font_4x6_tr);
        snprintf(line,sizeof(line),"#%02lu",(unsigned long)(p.id%10000)); oled.drawStr(0,y,line);
        oled.setFont(u8g2_font_5x7_tr);
        oled.drawStr(22,y,(!p.faces && !p.closed)?"...":shortFace(p.faces));
        oled.drawStr(42,y,actionText(p.actions));
        oled.drawStr(88,y,p.started?"En cours":"A venir");
        if(i<DISPLAY_ROWS-1) oled.drawHLine(3,y+4,122);
    }
}
// Page 3 : diagnostic des quatre lasers, sans commander les actionneurs.
// ETAT = presence filtree utilisee par le suivi automatique.
// OUT = niveau electrique brut, avant inversion et filtrage.
void drawDiagnostic() {
    oled.setFont(u8g2_font_9x15B_tr); centerText(15,"CAPTEURS LASER");
    oled.drawHLine(0,20,128);
    oled.setFont(u8g2_font_5x7_tr);
    oled.drawStr(1,32,"CAPTEUR"); oled.drawStr(48,32,"GPIO");
    oled.drawStr(70,32,"ETAT"); oled.drawStr(108,32,"OUT");
    oled.drawHLine(0,37,128);
    const char* labels[4]={"S0 PORT","S1 V1","S2 V2","S3 V3"};
    for(uint8_t i=0;i<4;i++) {
        int y=50+16*i;
        char pin[4]; snprintf(pin,sizeof(pin),"%u",unsigned(PIN_CAPTEURS[i]));
        oled.drawStr(1,y,labels[i]); oled.drawStr(48,y,pin);
        oled.drawStr(70,y,sensors[i].present?"DETECTE":"LIBRE");
        bool levelHigh=digitalRead(PIN_CAPTEURS[i])==HIGH;
        oled.drawStr(108,y,levelHigh?"HIGH":"LOW");
        oled.drawHLine(0,y+5,128);
    }
    if(!linkGood || fault) centerText(114,"DEFAUT / RELAIS OFF");
    else centerText(114,"RELAIS OFF");
    centerText(125,linkGood?"B4 : AUTO MIXTE":"I2C indisponible");
}
void drawDisplay() {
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
    Serial.begin(VITESSE_SERIAL);
    for(uint8_t i=0;i<3;i++) {
        digitalWrite(PIN_RELAIS[i],RELAIS_OFF); pinMode(PIN_RELAIS[i],OUTPUT);
        digitalWrite(PIN_RELAIS[i],RELAIS_OFF); relayChanged[i]=millis();
    }
    // PIN_ANCIEN_R4 = ancien R4, non utilise ; le garder inactif si le module est encore cable.
    if(PIN_ANCIEN_R4>=0) { digitalWrite(PIN_ANCIEN_R4,RELAIS_OFF); pinMode(PIN_ANCIEN_R4,OUTPUT); digitalWrite(PIN_ANCIEN_R4,RELAIS_OFF); }
    for(uint8_t i=0;i<4;i++) {
        pinMode(PIN_CAPTEURS[i],INPUT_PULLUP); sensors[i].raw=sensors[i].present=readPresence(i); sensors[i].changed=millis();
    }
    uartQR1.begin(VITESSE_QR,SERIAL_8N1,PIN_QR1_RX,PIN_QR1_TX); uartQR2.begin(VITESSE_QR,SERIAL_8N1,PIN_QR2_RX,PIN_QR2_TX);
    oled.begin(); oled.setBusClock(400000);
    linkInit=Wire1.begin(PIN_I2C_SDA,PIN_I2C_SCL,VITESSE_I2C); Wire1.setTimeOut(30);
    Serial.println(ACTIVER_VERINS?"[BOOT] COMMANDES PHYSIQUES AUTORISEES":"[BOOT] SIMULATION - relais physiques OFF");
    if(!linkInit) fail("Init I2C");
    drawDisplay();
}
void loop() {
    pollSensors();
    // S0 ouvre la fenetre avant de lire les QR ; aucun QR seul ne cree de colis.
    if(isAuto() && !fault) scanEdges();
    pollQR(uartQR1,state1,FACE_QR1,qrLocal); pollQR(uartQR2,state2,FACE_QR2,qrLocal);
    pollSlave();
    handleButtons();
    if(!fault && everLinked && sessionPending && millis()-sessionSentAt>REPONSE_ESCLAVE_MAX_MS) fail("Sync QR trop longue");
    if(isAuto() && !fault) {
        finishScanIfReady();
        if(!fault) stationEdges();
        if(!fault) retireCompleted();
        if(!fault) prepareStations();
    }
    if(displayDirty && millis()-lastDraw>=RAFRAICHISSEMENT_OLED_MS) drawDisplay();
    delay(1);
}

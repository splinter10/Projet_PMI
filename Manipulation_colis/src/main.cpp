#include <Arduino.h>
#include <Wire.h>
#include <VL53L1X.h>

// Protocole V2 inchange : compatible avec le dernier programme esclave.
constexpr uint8_t SLAVE_ADDR = 0x42;
constexpr uint8_t SIGNATURE = 0xA5, VERSION = 2, CMD_SESSION = 0xC1;
constexpr uint8_t PACKET_SIZE = 12;
constexpr uint32_t QR_GAP_MS = 80;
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
    for (unsigned i=0;i<256 && uart.available()>0;i++) {
        int v=uart.read(); if(v<0) break;
        uint8_t ch=uint8_t(v);
        if(ch=='\r' || ch=='\n' || ch==0x03) {
            if(s.receiving) { s.receiving=false; handler(face); }
        } else if(ch==0x02) s.receiving=false;
        else if(ch>=0x20 && ch!=0x7F) { s.receiving=true; s.lastByteMs=millis(); }
    }
    if(s.receiving && uart.available()==0 && millis()-s.lastByteMs>=QR_GAP_MS) {
        s.receiving=false; handler(face);
    }
}

#include <U8g2lib.h>
#include <cstdio>

// ============================================================
// CONFIGURATION : valeurs de temporisation A MESURER sur le banc.
// Aucun capteur de position verin : les temps ne prouvent pas la position.
// ============================================================
constexpr bool ENABLE_ACTUATORS=true; // commandes physiques autorisees (manuel et auto)
constexpr uint8_t RELAY_PINS[3]={7,6,5}; // brochage du vrai code maitre
constexpr uint8_t SENSOR_PINS[4]={12,13,14,21}; // S0, S1, S2, S3
constexpr uint8_t SENSOR_ACTIVE_LEVEL=LOW; // niveau ELECTRIQUE du KY-032 habituel
constexpr uint8_t RELAY_ON=LOW, RELAY_OFF=HIGH;
constexpr uint32_t SENSOR_ON_MS=25, SENSOR_OFF_MS=200;
constexpr uint32_t SCAN_GUARD_MS=150, SCAN_TIMEOUT_MS=8000;
constexpr uint32_t LINK_POLL_MS=30, SESSION_ACK_MS=300;
// Indices des boutons pour V1, V2, V3 : B3, B2, B1 (ordre inverse).
constexpr uint8_t MANUAL_BUTTON_BITS[3]={2,1,0};
constexpr uint32_t SETTLE_OUT_MS[3]={500,500,500}; // sortie, a mesurer
constexpr uint32_t SETTLE_IN_MS[3]={500,500,500};  // rentree, a mesurer
constexpr uint32_t STATION_WAIT_MS=30000, STATION_OCCUPIED_MS=10000;
constexpr uint8_t CAPACITY=16, DISPLAY_ROWS=4;
constexpr uint8_t LINK_SDA=10, LINK_SCL=11, OLED_SDA=8, OLED_SCL=9;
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
Parcel parcels[CAPACITY];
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

enum Mode : uint8_t { MANUAL, AUTO, DIAGNOSTIC, DIAGNOSTIC_TOF };
Mode mode=MANUAL;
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

// Diagnostic ToF independant des capteurs IR et des actionneurs.
constexpr uint8_t TOF_XSHUT[4]={1,2,39,40};
VL53L1X tof[4];
bool tofOK[4]={}, tofValid[4]={};
uint16_t tofDistance[4]={};
uint8_t tofIndex=0;

void initToF() {
    for(auto pin:TOF_XSHUT) {
        digitalWrite(pin,LOW); pinMode(pin,OUTPUT);
    }
    delay(10);
    for(uint8_t i=0;i<4;i++) {
        pinMode(TOF_XSHUT[i],INPUT); // pull-up du module, pas de HIGH impose
        delay(10);
        tof[i].setBus(&Wire);
        tof[i].setTimeout(60);
        tofOK[i]=tof[i].init();
        if(tofOK[i]) {
            tof[i].setAddress(0x30+i);
            tofOK[i]=tof[i].setDistanceMode(VL53L1X::Short)
                && tof[i].setMeasurementTimingBudget(33000);
        }
        if(!tofOK[i]) {
            digitalWrite(TOF_XSHUT[i],LOW);
            pinMode(TOF_XSHUT[i],OUTPUT);
        }
        Serial.printf("[TOF S%u] %s\n",i,tofOK[i]?"OK":"ERREUR INIT");
    }
}

// Une mesure a la fois, uniquement sur la page de test.
// Lecture bloquante bornee par le timeout de la bibliotheque.
void pollToF() {
    if(mode!=DIAGNOSTIC_TOF) return;
    uint8_t i=tofIndex;
    tofIndex=(tofIndex+1)%4;
    if(!tofOK[i]) return;
    tofDistance[i]=tof[i].readSingle();
    bool timeout=tof[i].timeoutOccurred();
    tofValid[i]=!timeout && tof[i].ranging_data.range_status==VL53L1X::RangeValid;
    if(timeout) {
        // Arreter ce capteur pour eviter une emission residuelle.
        digitalWrite(TOF_XSHUT[i],LOW);
        pinMode(TOF_XSHUT[i],OUTPUT);
        tofOK[i]=false; // redemarrage requis
    }
    displayDirty=true;
}

const char* shortFace(uint8_t m) {
    switch(m) { case 1:return "GCH"; case 2:return "DRT"; case 4:return "AVT";
    case 8:return "ARR"; case 0:return "INC"; default:return "AMB"; }
}
const char* actionText(uint8_t a) {
    switch(a) { case 1:return "V1"; case 3:return "V1 -> V2"; case 4:return "V3"; default:return "---"; }
}
uint8_t actionsFor(uint8_t faces) {
    switch(faces) { case 1:return 1; case 2:return 4; case 8:return 3; default:return 0; }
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
    digitalWrite(RELAY_PINS[i],ENABLE_ACTUATORS && on ? RELAY_ON : RELAY_OFF);
    Serial.printf("[%s] V%u %s\n",ENABLE_ACTUATORS?"RELAIS":"SIMU",i+1,on?"ON":"OFF");
    displayDirty=true;
}
void allOff() { for(uint8_t i=0;i<3;i++) setRelay(i,false); }
void fail(const char* reason) {
    if(fault) return;
    fault=reason; allOff(); manualBlocked=7;
    displayDirty=true; Serial.printf("[DEFAUT] %s ; commandes OFF (pas un arret de securite)\n",reason);
}
bool readPresence(uint8_t i) { return digitalRead(SENSOR_PINS[i])==SENSOR_ACTIVE_LEVEL; }
void pollSensors() {
    uint32_t now=millis();
    for(uint8_t i=0;i<4;i++) {
        auto &s=sensors[i]; s.rise=s.fall=false;
        bool raw=readPresence(i); // logique interne : true/HIGH = presence
        if(raw!=s.raw) { s.raw=raw; s.changed=now; if(mode==DIAGNOSTIC) displayDirty=true; }
        if(raw!=s.present && now-s.changed>=(raw?SENSOR_ON_MS:SENSOR_OFF_MS)) {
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
    Wire1.beginTransmission(SLAVE_ADDR); Wire1.write(p,sizeof(p));
    return Wire1.endTransmission()==0;
}
void addFaces(uint8_t bits) {
    if(mode!=AUTO || fault || !scanId) return;
    Parcel *p=findParcel(scanId); if(!p) { fail("Scan sans colis"); return; }
    uint8_t combined=p->faces|bits;
    if(combined==p->faces) return; // lectures repetees sans effet
    p->faces=combined; p->actions=actionsFor(combined); displayDirty=true;
    Serial.printf("[COLIS %lu] QR=%s, action=%s\n",(unsigned long)p->id,shortFace(combined),actionText(p->actions));
    if(ambiguous(combined)) fail("QR ambigu");
}
void qrLocal(Face f) {
    if(mode==MANUAL && !fault) { lastFace=f; displayDirty=true; }
    else addFaces(faceBit(f));
}
void pollSlave() {
    uint32_t now=millis();
    if(!linkInit || now-lastLinkPoll<LINK_POLL_MS) return;
    lastLinkPoll=now;
    uint8_t p[PACKET_SIZE]={};
    size_t n=Wire1.requestFrom(SLAVE_ADDR,PACKET_SIZE);
    if(n==PACKET_SIZE) for(uint8_t i=0;i<PACKET_SIZE;i++) p[i]=uint8_t(Wire1.read());
    while(Wire1.available()) Wire1.read();
    if(n!=PACKET_SIZE || p[0]!=SIGNATURE || p[1]!=VERSION || (p[6]&0xF3) ||
       (p[7]!=0 && p[7]!=AVANT && p[7]!=ARRIERE) || (p[10]&0xF0) || p[11]>1) {
        linkGood=false; buttons=0; allOff(); manualBlocked=7; b4Armed=false;
        if(everLinked || mode==AUTO) fail("Liaison I2C");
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
    if(mode==AUTO && !fault && scanId && !sessionPending && echoedSession==scanId) addFaces(p[6]);
}
void beginScan() {
    if(scanId || sessionPending) { fail("Colis trop proches"); return; }
    if(parcelCount==CAPACITY) { fail("File pleine"); return; }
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
    if(now-scanStarted>SCAN_TIMEOUT_MS) { fail("Scan trop long"); return; }
    if(!scanCleared || now-scanClearAt<SCAN_GUARD_MS || sessionPending || slaveBusy ||
       state1.receiving || state2.receiving || now-lastPacketAt>LINK_POLL_MS+5 ||
       int32_t(lastPacketAt-(scanClearAt+SCAN_GUARD_MS))<0) return;
    Parcel *p=findParcel(scanId); if(!p) { fail("Fin scan invalide"); return; }
    // La fenetre doit inclure physiquement les quatre zones de lecture.
    p->closed=true;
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
            uint32_t settle=relayActive[i]?SETTLE_OUT_MS[i]:SETTLE_IN_MS[i];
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
        if(s.id && !s.occupied && now-s.assignedAt>STATION_WAIT_MS) { fail("Attente station"); return; }
        if(s.occupied && now-s.arrivedAt>STATION_OCCUPIED_MS) { fail("Colis bloque"); return; }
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
    for(auto &sensor:sensors) sensor.rise=sensor.fall=false;
    // B4 : MANUEL -> AUTO -> DIAGNOSTIC IR -> DIAGNOSTIC TOF -> MANUEL.
    switch(mode) {
        case MANUAL: mode=AUTO; break;
        case AUTO: mode=DIAGNOSTIC; break;
        case DIAGNOSTIC: mode=DIAGNOSTIC_TOF;
            for(auto &v:tofValid) v=false;
            tofIndex=0; break;
        default: mode=MANUAL; break;
    }
    // Le compteur des colis termines et leurs numeros restent conserves.
    Serial.println(mode==AUTO?"[MODE] AUTO":mode==DIAGNOSTIC?"[MODE] DIAGNOSTIC IR":mode==DIAGNOSTIC_TOF?"[MODE] DIAGNOSTIC TOF":"[MODE] MANUEL");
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
    if(mode==DIAGNOSTIC || mode==DIAGNOSTIC_TOF) { allOff(); return; }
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
    oled.setFont(u8g2_font_9x15B_tr); centerText(15,"AUTO"); oled.drawHLine(3,20,122);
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
// Page 3 : mesure des entrees IR, sans commander les actionneurs.
// ETAT = presence filtree utilisee par le suivi automatique.
// OUT = niveau electrique brut, avant inversion et filtrage.
void drawDiagnostic() {
    oled.setFont(u8g2_font_9x15B_tr); centerText(15,"CAPTEURS IR");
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
        bool levelHigh=sensors[i].raw?(SENSOR_ACTIVE_LEVEL==HIGH):(SENSOR_ACTIVE_LEVEL==LOW);
        oled.drawStr(108,y,levelHigh?"HIGH":"LOW");
        oled.drawHLine(0,y+5,128);
    }
    if(!linkGood || fault) centerText(114,"DEFAUT / RELAIS OFF");
    else centerText(114,"RELAIS OFF");
    centerText(125,linkGood?"B4 : ToF":"I2C indisponible");
}
void drawDiagnosticToF() {
    oled.setFont(u8g2_font_9x15B_tr); centerText(15,"CAPTEURS ToF");
    oled.drawHLine(0,20,128);
    oled.setFont(u8g2_font_6x10_tf);
    oled.drawStr(2,33,"CAPTEUR"); oled.drawStr(72,33,"DIST.");
    const char* labels[4]={"S0 PORT","S1 V1","S2 V2","S3 V3"};
    for(uint8_t i=0;i<4;i++) {
        int y=49+16*i;
        char value[20];
        if(!tofOK[i]) snprintf(value,sizeof(value),"ERR");
        else if(!tofValid[i]) snprintf(value,sizeof(value),"---");
        else snprintf(value,sizeof(value),"%u mm",unsigned(tofDistance[i]));
        oled.drawStr(2,y,labels[i]); oled.drawStr(72,y,value);
        oled.drawHLine(0,y+4,128);
    }
    centerText(114,(!linkGood || fault)?"DEFAUT / OFF":"RELAIS OFF");
    centerText(125,linkGood?"B4 : MANUEL":"I2C indisponible");
}

void drawDisplay() {
    oled.clearBuffer(); oled.setDrawColor(1);
    if(mode==DIAGNOSTIC_TOF) drawDiagnosticToF();
    else if(mode==DIAGNOSTIC) drawDiagnostic();
    else if(fault || !linkGood || (sessionPending && mode==MANUAL)) {
        oled.setFont(u8g2_font_6x10_tf); centerText(17,fault?"DEFAUT":"ATTENTE I2C");
        oled.drawHLine(0,24,128); oled.setFont(u8g2_font_5x7_tr);
        if(fault) { centerText(47,fault); centerText(75,"Vider le convoyeur"); centerText(90,"B4 : changer mode"); }
    } else if(mode==MANUAL) drawManual(); else drawAuto();
    oled.sendBuffer(); displayDirty=false; lastDraw=millis();
}
void setup() {
    Serial.begin(115200);
    for(uint8_t i=0;i<3;i++) {
        digitalWrite(RELAY_PINS[i],RELAY_OFF); pinMode(RELAY_PINS[i],OUTPUT);
        digitalWrite(RELAY_PINS[i],RELAY_OFF); relayChanged[i]=millis();
    }
    // GPIO4 = ancien R4, non utilise ; le garder inactif si le module est encore cable.
    digitalWrite(4,RELAY_OFF); pinMode(4,OUTPUT); digitalWrite(4,RELAY_OFF);
    for(uint8_t i=0;i<4;i++) {
        pinMode(SENSOR_PINS[i],INPUT_PULLUP); sensors[i].raw=sensors[i].present=readPresence(i); sensors[i].changed=millis();
    }
    uartQR1.begin(9600,SERIAL_8N1,15,16); uartQR2.begin(9600,SERIAL_8N1,17,18);
    oled.begin(); oled.setBusClock(400000);
    Wire.setClock(400000);
    initToF();
    linkInit=Wire1.begin(LINK_SDA,LINK_SCL,100000); Wire1.setTimeOut(30);
    Serial.println(ENABLE_ACTUATORS?"[BOOT] COMMANDES PHYSIQUES AUTORISEES":"[BOOT] SIMULATION - relais physiques OFF");
    if(!linkInit) fail("Init I2C");
    drawDisplay();
}
void loop() {
    pollSensors();
    // S0 ouvre la fenetre avant de lire les QR ; aucun QR seul ne cree de colis.
    if(mode==AUTO && !fault) scanEdges();
    pollQR(uartQR1,state1,GAUCHE,qrLocal); pollQR(uartQR2,state2,DROITE,qrLocal);
    pollSlave();
    handleButtons();
    if(!fault && everLinked && sessionPending && millis()-sessionSentAt>SESSION_ACK_MS) fail("Sync QR trop longue");
    if(mode==AUTO && !fault) {
        finishScanIfReady();
        if(!fault) stationEdges();
        if(!fault) retireCompleted();
        if(!fault) prepareStations();
    }
    pollToF();
    if(displayDirty && millis()-lastDraw>=80) drawDisplay();
    delay(1);
}

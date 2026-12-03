#include <Arduino.h>
#include <Wire.h>

// Protocole commun aux DEUX ESP32 (flasher les deux programmes).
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


// QR3 = AVANT, QR4 = ARRIERE ; boutons B1...B4 actifs a LOW.
HardwareSerial uartQR3(1), uartQR4(2);
constexpr uint8_t QR3_RX=15, QR3_TX=16, QR4_RX=17, QR4_TX=18;
constexpr uint8_t LINK_SDA=10, LINK_SCL=11;
constexpr uint8_t BUTTON_PINS[4]={4,5,6,7};
constexpr uint32_t DEBOUNCE_MS=35;
struct ButtonState { bool raw=false, stable=false, armed=false; uint32_t changed=0; };
ButtonState buttons[4];
QRState state3,state4;
portMUX_TYPE dataMux=portMUX_INITIALIZER_UNLOCKED;
// Donnees protegees entre callbacks I2C et loop.
uint32_t requestedSession=0, publishedSession=0;
uint8_t publishedMask=0, publishedFace=0, buttonMask=0, publishedBusy=0;
uint16_t publishedCounter=0;
// Variables locales a loop.
uint32_t session=0;
uint8_t mask=0, lastFace=0;
uint16_t counter=0;

void readButtons() {
    uint8_t m=0; uint32_t now=millis();
    for(uint8_t i=0;i<4;i++) {
        auto &b=buttons[i]; bool raw=digitalRead(BUTTON_PINS[i])==LOW;
        if(raw!=b.raw) { b.raw=raw; b.changed=now; }
        if(now-b.changed>=DEBOUNCE_MS && b.stable!=raw) {
            b.stable=raw;
            if(!raw) b.armed=true;
        }
        if(b.armed && b.stable) m|=uint8_t(1u<<i);
    }
    portENTER_CRITICAL(&dataMux); buttonMask=m; portEXIT_CRITICAL(&dataMux);
}
void onMasterReceive(int count) {
    uint8_t data[5]={}; int n=0;
    while(Wire1.available()) { int v=Wire1.read(); if(n<5) data[n]=uint8_t(v); n++; }
    if(count!=5 || n!=5 || data[0]!=CMD_SESSION) return;
    uint32_t wanted=read32(data+1);
    portENTER_CRITICAL(&dataMux); requestedSession=wanted; portEXIT_CRITICAL(&dataMux);
}
void onMasterRequest() {
    uint8_t p[PACKET_SIZE]={SIGNATURE,VERSION};
    portENTER_CRITICAL(&dataMux);
    write32(p+2,publishedSession); p[6]=publishedMask; p[7]=publishedFace;
    p[8]=uint8_t(publishedCounter); p[9]=uint8_t(publishedCounter>>8);
    p[10]=buttonMask; p[11]=publishedBusy;
    portEXIT_CRITICAL(&dataMux);
    Wire1.write(p,sizeof(p));
}
void qrDetected(Face f) {
    lastFace=f; counter++;
    if(session) mask|=faceBit(f); // cumul par colis : retransmission sans perte ni doublon
    Serial.printf("[QR%u] session %lu\n",unsigned(f),(unsigned long)session);
}
void publish() {
    portENTER_CRITICAL(&dataMux);
    publishedSession=session; publishedMask=mask; publishedFace=lastFace;
    publishedCounter=counter; publishedBusy=state3.receiving || state4.receiving;
    portEXIT_CRITICAL(&dataMux);
}
void setup() {
    Serial.begin(115200);
    for(uint8_t i=0;i<4;i++) {
        pinMode(BUTTON_PINS[i],INPUT_PULLUP);
        bool p=digitalRead(BUTTON_PINS[i])==LOW;
        buttons[i].raw=buttons[i].stable=p; buttons[i].armed=!p; buttons[i].changed=millis();
    }
    uartQR3.begin(9600,SERIAL_8N1,QR3_RX,QR3_TX);
    uartQR4.begin(9600,SERIAL_8N1,QR4_RX,QR4_TX);
    Wire1.onRequest(onMasterRequest); Wire1.onReceive(onMasterReceive);
    if(!Wire1.begin(SLAVE_ADDR,LINK_SDA,LINK_SCL,100000)) Serial.println("[I2C] Erreur init");
    else Serial.println("[I2C] Esclave pret, protocole V2");
}
void loop() {
    uint32_t wanted;
    portENTER_CRITICAL(&dataMux); wanted=requestedSession; portEXIT_CRITICAL(&dataMux);
    if(wanted!=session) {
        clearQR(uartQR3,state3); clearQR(uartQR4,state4);
        session=wanted; mask=0; publish();
    }
    readButtons();
    pollQR(uartQR3,state3,AVANT,qrDetected);
    pollQR(uartQR4,state4,ARRIERE,qrDetected);
    publish();
    delay(1);
}

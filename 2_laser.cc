#include <Arduino.h>
#include <Wire.h>
#include <U8g2lib.h>

// ==========================================
// CHOIX DU TYPE DE CAPTEUR
// 0 = VL53L0X
// 1 = VL53L1X
// ==========================================

#define USE_VL53L1X 0

#if USE_VL53L1X
    #include <VL53L1X.h>
    VL53L1X sensor1;
    VL53L1X sensor2;
#else
    #include <VL53L0X.h>
    VL53L0X sensor1;
    VL53L0X sensor2;
#endif

// ==========================================
// BROCHAGE ESP32
// ==========================================

#define SDA_PIN 21
#define SCL_PIN 22

#define XSHUT_1 25
#define XSHUT_2 26

// ==========================================
// ADRESSES I2C
// ==========================================

#define OLED_ADDRESS 0x3C
#define SENSOR1_ADDRESS 0x30
#define SENSOR2_ADDRESS 0x31

// ==========================================
// PARAMETRES
// ==========================================

#define MEASUREMENT_TIME_US 33000
#define SENSOR_TIMEOUT_MS 200
#define LOOP_DELAY_MS 50

// ==========================================
// ECRAN OLED 0.96" - SSD1306 128x64
// ==========================================

U8G2_SSD1306_128X64_NONAME_F_HW_I2C oled(
    U8G2_R0,
    U8X8_PIN_NONE,
    SCL_PIN,
    SDA_PIN
);

// ==========================================
// VARIABLES
// ==========================================

uint16_t distance1 = 0;
uint16_t distance2 = 0;

bool sensor1OK = false;
bool sensor2OK = false;

bool valid1 = false;
bool valid2 = false;

// ==========================================
// INITIALISATION DES CAPTEURS
// ==========================================

void initSensors()
{
    // Desactivation des deux capteurs
    pinMode(XSHUT_1, OUTPUT);
    pinMode(XSHUT_2, OUTPUT);

    digitalWrite(XSHUT_1, LOW);
    digitalWrite(XSHUT_2, LOW);

    delay(20);

    // --------------------------------------
    // CAPTEUR 1
    // --------------------------------------

    // Liberation de XSHUT
    pinMode(XSHUT_1, INPUT);

    delay(20);

    sensor1.setTimeout(SENSOR_TIMEOUT_MS);

    if (sensor1.init())
    {
        sensor1.setAddress(SENSOR1_ADDRESS);

        #if USE_VL53L1X
            sensor1.setDistanceMode(VL53L1X::Short);
        #endif

        sensor1.setMeasurementTimingBudget(
            MEASUREMENT_TIME_US
        );

        sensor1OK = true;

        Serial.println("Capteur 1 : OK");
    }
    else
    {
        pinMode(XSHUT_1, OUTPUT);
        digitalWrite(XSHUT_1, LOW);

        Serial.println("Capteur 1 : ERREUR");
    }

    // --------------------------------------
    // CAPTEUR 2
    // --------------------------------------

    pinMode(XSHUT_2, INPUT);

    delay(20);

    sensor2.setTimeout(SENSOR_TIMEOUT_MS);

    if (sensor2.init())
    {
        sensor2.setAddress(SENSOR2_ADDRESS);

        #if USE_VL53L1X
            sensor2.setDistanceMode(VL53L1X::Short);
        #endif

        sensor2.setMeasurementTimingBudget(
            MEASUREMENT_TIME_US
        );

        sensor2OK = true;

        Serial.println("Capteur 2 : OK");
    }
    else
    {
        pinMode(XSHUT_2, OUTPUT);
        digitalWrite(XSHUT_2, LOW);

        Serial.println("Capteur 2 : ERREUR");
    }
}

// ==========================================
// LECTURE DES CAPTEURS
// ==========================================

void readSensors()
{
    valid1 = false;
    valid2 = false;

    // --------------------------------------
    // MESURE CAPTEUR 1
    // --------------------------------------

    if (sensor1OK)
    {
        #if USE_VL53L1X

            distance1 = sensor1.readSingle();

            valid1 = !sensor1.timeoutOccurred()
                && sensor1.ranging_data.range_status
                   == VL53L1X::RangeValid;

        #else

            distance1 =
                sensor1.readRangeSingleMillimeters();

            valid1 = !sensor1.timeoutOccurred()
                && distance1 < 8190;

        #endif
    }

    // --------------------------------------
    // MESURE CAPTEUR 2
    // --------------------------------------

    if (sensor2OK)
    {
        #if USE_VL53L1X

            distance2 = sensor2.readSingle();

            valid2 = !sensor2.timeoutOccurred()
                && sensor2.ranging_data.range_status
                   == VL53L1X::RangeValid;

        #else

            distance2 =
                sensor2.readRangeSingleMillimeters();

            valid2 = !sensor2.timeoutOccurred()
                && distance2 < 8190;

        #endif
    }
}

// ==========================================
// AFFICHAGE OLED
// ==========================================

void updateOLED()
{
    oled.clearBuffer();

    // --------------------------------------
    // TITRE
    // --------------------------------------

    oled.setFont(u8g2_font_6x12_tf);

    oled.drawStr(25, 10, "CAPTEURS ToF");
    oled.drawHLine(0, 14, 128);

    // --------------------------------------
    // CAPTEUR 1
    // --------------------------------------

    oled.setFont(u8g2_font_6x12_tf);
    oled.setCursor(0, 25);
    oled.print("C1:");

    if (valid1)
    {
        oled.print(distance1);
        oled.print(" mm");

        oled.setFont(u8g2_font_7x13B_tf);
        oled.setCursor(24, 38);

        oled.print(distance1 / 10.0, 1);
        oled.print(" cm");
    }
    else
    {
        oled.print(" ERREUR");
    }

    // Ligne de separation
    oled.drawHLine(0, 40, 128);

    // --------------------------------------
    // CAPTEUR 2
    // --------------------------------------

    oled.setFont(u8g2_font_6x12_tf);
    oled.setCursor(0, 51);
    oled.print("C2:");

    if (valid2)
    {
        oled.print(distance2);
        oled.print(" mm");

        oled.setFont(u8g2_font_7x13B_tf);
        oled.setCursor(24, 63);

        oled.print(distance2 / 10.0, 1);
        oled.print(" cm");
    }
    else
    {
        oled.print(" ERREUR");
    }

    oled.sendBuffer();
}

// ==========================================
// AFFICHAGE MONITEUR SERIE
// ==========================================

void updateSerial()
{
    Serial.print("Capteur 1 : ");

    if (valid1)
    {
        Serial.print(distance1);
        Serial.print(" mm");
    }
    else
    {
        Serial.print("ERREUR");
    }

    Serial.print(" | Capteur 2 : ");

    if (valid2)
    {
        Serial.print(distance2);
        Serial.println(" mm");
    }
    else
    {
        Serial.println("ERREUR");
    }
}

// ==========================================
// SETUP
// ==========================================

void setup()
{
    Serial.begin(115200);

    // Initialisation I2C
    Wire.begin(SDA_PIN, SCL_PIN);
    Wire.setClock(100000);

    // Initialisation OLED
    oled.setI2CAddress(OLED_ADDRESS << 1);
    oled.begin();

    oled.clearBuffer();

    oled.setFont(u8g2_font_6x12_tf);
    oled.drawStr(10, 25, "Initialisation");
    oled.drawStr(10, 40, "des capteurs...");

    oled.sendBuffer();

    // Initialisation des capteurs
    initSensors();

    delay(500);
}

// ==========================================
// LOOP
// ==========================================

void loop()
{
    readSensors();

    updateOLED();

    updateSerial();

    delay(LOOP_DELAY_MS);
}
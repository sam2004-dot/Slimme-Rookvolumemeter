#include <Arduino.h>
#include <SPI.h>
#include <LoRa.h>
#include <Adafruit_MAX31855.h>
#include <math.h>

#define LORA_SCK   5
#define LORA_MISO  19
#define LORA_MOSI  27
#define LORA_SS    18
#define LORA_RST   23
#define LORA_DIO0  26

#define LORA_FREQ 868E6

// MAX31855
#define MAX_CLK 14
#define MAX_CS  13
#define MAX_DO  25

// MPXV7002DP
#define PRESSURE_PIN 36

// KY-008 laser
#define LASER_PIN 2

// LDR
#define LDR_PIN 39

const float TEMP_START = 50.0f;
const float TEMP_STOP = 45.0f;
bool metingenActief = false;

const float R1 = 4700.0f;
const float R2 = 5600.0f;
const float SENSOR_SUPPLY_V = 5.0f;

// MPXV7002DP overdracht
const float SENSOR_OFFSET = 0.5f;
const float SENSOR_SENSITIVITY = 0.2f;

// Nulcorrectie
float pressureOffsetPa = 0.0f;

// LDR-referentie
const int LDR_CLEAR = 3000;
const int LDR_DARK = 200;

// druk
const float ATM_PRESSURE_PA = 101325.0f;
const float R_AIR = 287.05f;

// Pitotbuis correctie
const float PITOT_COEFFICIENT = 1.0f;

// Elke 1 seconden verzenden
const unsigned long SEND_INTERVAL = 1000;

unsigned long lastSend = 0;
uint32_t packetNumber = 0;

Adafruit_MAX31855 thermocouple(
    MAX_CLK,
    MAX_CS,
    MAX_DO
);

float readVoltage(int pin) {
    float total = 0.0f;

    for (int i = 0; i < 20; i++) {
        total += analogReadMilliVolts(pin);
        delay(2);
    }

    return (total / 20.0f) / 1000.0f;
}

float readRawPressurePa() {
    float adcVoltage = readVoltage(PRESSURE_PIN);

    float sensorVoltage =
        adcVoltage * (R1 + R2) / R2;

    float pressureKPa =
        ((sensorVoltage / SENSOR_SUPPLY_V)
         - SENSOR_OFFSET)
        / SENSOR_SENSITIVITY;

    return pressureKPa * 1000.0f;
}

float readPressurePa() {
    return readRawPressurePa() - pressureOffsetPa;
}

void calibratePressure() {
    Serial.println("Druksensor kalibreren...");
    Serial.println(
        "Zorg dat beide drukpoorten dezelfde druk hebben."
    );

    delay(2000);

    float total = 0.0f;
    const int samples = 50;

    for (int i = 0; i < samples; i++) {
        total += readRawPressurePa();
        delay(10);
    }

    pressureOffsetPa = total / samples;

    Serial.print("Druk-offset: ");
    Serial.print(pressureOffsetPa, 2);
    Serial.println(" Pa");
}

int readLDR() {
    long total = 0;

    for (int i = 0; i < 20; i++) {
        total += analogRead(LDR_PIN);
        delay(2);
    }

    return total / 20;
}


float calculateLightPercent(int ldrValue) {
    float percentage =
        ((float)(ldrValue - LDR_DARK) * 100.0f)
        / (LDR_CLEAR - LDR_DARK);

    return constrain(percentage, 0.0f, 100.0f);
}

float calculateDensity(float temperatureC) {
    float temperatureK = temperatureC + 273.15f;

    if (temperatureK <= 0.0f) {
        return NAN;
    }

    return ATM_PRESSURE_PA /
           (R_AIR * temperatureK);
}

float calculateVelocity(
    float pressurePa,
    float density
) {
    if (!isfinite(pressurePa) ||
        !isfinite(density) ||
        density <= 0.0f) {
        return NAN;
    }

    if (pressurePa <= 0.0f) {
        return 0.0f;
    }

    return PITOT_COEFFICIENT *
           sqrtf((2.0f * pressurePa) / density);
}


void setupLoRa() {
    SPI.begin(
        LORA_SCK,
        LORA_MISO,
        LORA_MOSI,
        LORA_SS
    );

    LoRa.setPins(
        LORA_SS,
        LORA_RST,
        LORA_DIO0
    );

    if (!LoRa.begin(LORA_FREQ)) {
        Serial.println("LoRa initialisatie mislukt!");

        while (true) {
            delay(1000);
        }
    }

    LoRa.setSyncWord(0x12);
    LoRa.setSpreadingFactor(7);
    LoRa.setSignalBandwidth(125E3);
    LoRa.setCodingRate4(5);
    LoRa.setTxPower(14);

    Serial.println("LoRa klaar!");
}

void floatToJson(
    float value,
    char* buffer,
    size_t bufferSize,
    int decimals = 2
) {
    if (!isfinite(value)) {
        snprintf(buffer, bufferSize, "null");
        return;
    }

    snprintf(
        buffer,
        bufferSize,
        "%.*f",
        decimals,
        value
    );
}

void setup() {
    Serial.begin(115200);
    delay(2000);

    Serial.println();
    Serial.println("============================");
    Serial.println("SLIMME ROOKVOLUMEMETER");
    Serial.println("LILYGO T-BEAM SENDER");
    Serial.println("============================");

    pinMode(PRESSURE_PIN, INPUT);
    pinMode(LDR_PIN, INPUT);
    pinMode(LASER_PIN, OUTPUT);
    digitalWrite(LASER_PIN, LOW);

    analogReadResolution(12);

    analogSetPinAttenuation(
        PRESSURE_PIN,
        ADC_11db
    );

    analogSetPinAttenuation(
        LDR_PIN,
        ADC_11db
    );

    delay(500);

    calibratePressure();
    setupLoRa();

    Serial.println("Sender klaar!");
}



void loop() {
    if (millis() - lastSend < SEND_INTERVAL) {
        return;
    }

    lastSend = millis();

    // 1. Temperatuur blijft altijd actief
    float temperatureC = thermocouple.readCelsius();

    bool temperatureValid = isfinite(temperatureC);

    // 2. Metingen activeren of deactiveren
    if (!temperatureValid) {
        metingenActief = false;
    }
    else if (!metingenActief && temperatureC >= TEMP_START) {
        metingenActief = true;
        Serial.println("Temperatuur bereikt: metingen gestart!");
    }
    else if (metingenActief && temperatureC <= TEMP_STOP) {
        metingenActief = false;
        Serial.println("Temperatuur te laag: metingen gestopt!");
    }

    // 3. Laser schakelen
    digitalWrite(
        LASER_PIN,
        metingenActief ? HIGH : LOW
    );

    // 4. Standaard ongeldige meetwaarden
    float pressurePa = NAN;
    float density = NAN;
    float velocityMs = NAN;
    float velocityKmh = NAN;
    int ldrRaw = -1;
    float lightPercent = NAN;

    // 5. Alleen meten boven temperatuurdrempel
    if (metingenActief) {
        pressurePa = readPressurePa();

        density = calculateDensity(temperatureC);

        velocityMs = calculateVelocity(
            pressurePa,
            density
        );

        if (isfinite(velocityMs)) {
            velocityKmh = velocityMs * 3.6f;
        }

        // Laser even laten stabiliseren
        delay(100);

        ldrRaw = readLDR();

        lightPercent = calculateLightPercent(ldrRaw);
    }

    // 6. JSON voorbereiden
    char tempJson[24];
    char pressureJson[24];
    char densityJson[24];
    char velocityMsJson[24];
    char velocityKmhJson[24];
    char ldrJson[24];
    char lightJson[24];

    floatToJson(temperatureC, tempJson, sizeof(tempJson));
    floatToJson(pressurePa, pressureJson, sizeof(pressureJson));
    floatToJson(density, densityJson, sizeof(densityJson), 3);
    floatToJson(velocityMs, velocityMsJson, sizeof(velocityMsJson));
    floatToJson(velocityKmh, velocityKmhJson, sizeof(velocityKmhJson));
    floatToJson(lightPercent, lightJson, sizeof(lightJson));

    if (ldrRaw >= 0) {
        snprintf(ldrJson, sizeof(ldrJson), "%d", ldrRaw);
    } else {
        strcpy(ldrJson, "null");
    }

    // 7. JSON samenstellen
    char json[320];

    int jsonLength = snprintf(
        json,
        sizeof(json),
        "{"
        "\"device\":\"tbeam_sender\","
        "\"packet\":%lu,"
        "\"active\":%s,"
        "\"temperature_c\":%s,"
        "\"pressure_pa\":%s,"
        "\"density_kg_m3\":%s,"
        "\"velocity_ms\":%s,"
        "\"velocity_kmh\":%s,"
        "\"ldr_raw\":%s,"
        "\"light_pct\":%s"
        "}",
        (unsigned long)packetNumber,
        metingenActief ? "true" : "false",
        tempJson,
        pressureJson,
        densityJson,
        velocityMsJson,
        velocityKmhJson,
        ldrJson,
        lightJson
    );

    if (jsonLength < 0 ||
        jsonLength >= (int)sizeof(json)) {
        Serial.println("JSON-buffer te klein!");
        return;
    }

    // 8. Gegevens tonen
    Serial.println(json);

    // 9. Via LoRa versturen
    if (LoRa.beginPacket()) {
        LoRa.print(json);

        if (LoRa.endPacket() == 1) {
            Serial.println("LoRa pakket verzonden!");
            packetNumber++;
        }
    }
}

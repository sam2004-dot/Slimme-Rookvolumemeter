#include <Arduino.h>
#include <SPI.h>
#include <LoRa.h>

#define LORA_SCK   5
#define LORA_MISO  19
#define LORA_MOSI  27
#define LORA_SS    18
#define LORA_RST   23
#define LORA_DIO0  26

#define LORA_FREQ 868E6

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
        Serial.println(
            "LoRa initialisatie mislukt!"
        );

        while (true) {
            delay(1000);
        }
    }

    LoRa.setSyncWord(0x12);
    LoRa.setSpreadingFactor(7);
    LoRa.setSignalBandwidth(125E3);
    LoRa.setCodingRate4(5);

    Serial.println("LoRa receiver klaar!");
}

void setup() {
    Serial.begin(115200);
    delay(2000);

    Serial.println();
    Serial.println("Slimme Rookvolumemeter");
    Serial.println("T-Beam Receiver");

    setupLoRa();

    Serial.println(
        "Wachten op LoRa pakketten..."
    );
}

void loop() {
    int packetSize = LoRa.parsePacket();

    if (packetSize == 0) {
        return;
    }

    String receivedData = "";

    while (LoRa.available()) {
        receivedData += (char)LoRa.read();
    }

    receivedData.trim();

    if (
        receivedData.startsWith("{") &&
        receivedData.endsWith("}")
    ) {

        Serial.println(receivedData);
    }
}

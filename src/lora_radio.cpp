#include "lora_radio.h"
#include "lora_pins.h"

#if LORA_ENABLED
#include <LoRa.h>
#include <SPI.h>

#if LORA_USE_VSPI
static SPIClass& loraSPI = SPI;
#else
static SPIClass loraSPI(HSPI);
#endif

bool loraRadioReady = false;

bool loraRadioInit() {
  loraSPI.begin(LORA_SPI_SCK, LORA_SPI_MISO, LORA_SPI_MOSI, LORA_CS);
  LoRa.setSPI(loraSPI);
  LoRa.setPins(LORA_CS, LORA_RST, LORA_DIO0);

  if (!LoRa.begin((long)(LORA_FREQ_MHZ * 1E6))) {
    loraRadioReady = false;
    return false;
  }

  LoRa.setSyncWord(LORA_SYNC_WORD);
  LoRa.setTxPower(LORA_TX_POWER_DBM);
  LoRa.setSpreadingFactor(LORA_SPREADING_FACTOR);
  LoRa.setSignalBandwidth(LORA_SIGNAL_BANDWIDTH);
  LoRa.setCodingRate4(LORA_CODING_RATE);
  LoRa.setPreambleLength(LORA_PREAMBLE_LENGTH);
  LoRa.enableCrc();

  loraRadioReady = true;
  return true;
}

bool loraRadioSend(const uint8_t* data, size_t len) {
  if (!loraRadioReady || !data || len == 0) {
    return false;
  }
  if (len > 255) {
    len = 255;
  }
  LoRa.beginPacket();
  LoRa.write(data, len);
  return LoRa.endPacket() == 1;
}

void loraRadioTask(void* parameter) {
  (void)parameter;
  unsigned long lastHeartbeat = 0;

  for (;;) {
    if (!loraRadioReady) {
      vTaskDelay(1000 / portTICK_PERIOD_MS);
      continue;
    }

    int packetSize = LoRa.parsePacket();
    while (packetSize > 0) {
      Serial.print("LoRa RX rssi=");
      Serial.print(LoRa.packetRssi());
      Serial.print(" snr=");
      Serial.print(LoRa.packetSnr());
      Serial.print(" ");
      while (LoRa.available()) {
        Serial.write((char)LoRa.read());
      }
      Serial.println();
      packetSize = LoRa.parsePacket();
    }

    const unsigned long now = millis();
    if (LORA_HEARTBEAT_SEC > 0 &&
        (now - lastHeartbeat) >= (unsigned long)LORA_HEARTBEAT_SEC * 1000UL) {
      lastHeartbeat = now;
      const char ping[] = "ping";
      loraRadioSend(reinterpret_cast<const uint8_t*>(ping), sizeof(ping) - 1);
    }

    vTaskDelay(50 / portTICK_PERIOD_MS);
  }
}

#else

bool loraRadioReady = false;

bool loraRadioInit() {
  return false;
}

bool loraRadioSend(const uint8_t* data, size_t len) {
  (void)data;
  (void)len;
  return false;
}

void loraRadioTask(void* parameter) {
  (void)parameter;
  vTaskDelete(nullptr);
}

#endif
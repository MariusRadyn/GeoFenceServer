#include "lora_radio.h"
#include "lora_pins.h"

#if LORA_ENABLED
#include <LoRa.h>
#include <SPI.h>
#include <driver/gpio.h>

#if LORA_USE_VSPI
static SPIClass& loraSPI = SPI;
#else
static SPIClass loraSPI(HSPI);
#endif

bool loraRadioReady = false;

void loraGpioEarlyInit() {
  // Strapping-safe bring-up before SPI/LCD/WiFi (module may share keypad header).
  gpio_reset_pin((gpio_num_t)LORA_CS);
  pinMode(LORA_CS, OUTPUT);
  digitalWrite(LORA_CS, HIGH);

  gpio_reset_pin((gpio_num_t)LORA_RST);
  pinMode(LORA_RST, OUTPUT);
  digitalWrite(LORA_RST, HIGH);

  gpio_reset_pin((gpio_num_t)LORA_SPI_SCK);
  pinMode(LORA_SPI_SCK, OUTPUT);
  digitalWrite(LORA_SPI_SCK, LOW);

  gpio_reset_pin((gpio_num_t)LORA_SPI_MOSI);
  pinMode(LORA_SPI_MOSI, OUTPUT);
  digitalWrite(LORA_SPI_MOSI, LOW);

  gpio_reset_pin((gpio_num_t)LORA_SPI_MISO);
  pinMode(LORA_SPI_MISO, INPUT);

  gpio_reset_pin((gpio_num_t)LORA_DIO0);
  pinMode(LORA_DIO0, INPUT);

  // Keypad columns on same connector — pull up so GPIO 0/2 are not floating low
#if !KEYPAD_ENABLED
  gpio_reset_pin((gpio_num_t)KEYPAD_COL_GPIO_0);
  pinMode(KEYPAD_COL_GPIO_0, INPUT_PULLUP);
  gpio_reset_pin((gpio_num_t)KEYPAD_COL_GPIO_2);
  pinMode(KEYPAD_COL_GPIO_2, INPUT_PULLUP);
  gpio_reset_pin((gpio_num_t)KEYPAD_COL_GPIO_4);
  pinMode(KEYPAD_COL_GPIO_4, INPUT_PULLUP);
#endif
}

// Runs before setup() — reduces strap/load issues when LoRa is powered with ESP32
void initVariant() {
  loraGpioEarlyInit();
}

bool loraRadioInit() {
  loraGpioEarlyInit();
  digitalWrite(LORA_RST, LOW);
  delay(10);
  digitalWrite(LORA_RST, HIGH);
  delay(20);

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

void loraGpioEarlyInit() {}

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
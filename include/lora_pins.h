#ifndef LORA_PINS_H
#define LORA_PINS_H

// ---------------------------------------------------------------------------
// Compile-time: keypad **or** LoRa on ESP32 VSPI — not both (same GPIOs).
// ---------------------------------------------------------------------------
#define USE_KEYPAD false
#define USE_LORA_RADIO true

#if (USE_KEYPAD && USE_LORA_RADIO) || (!USE_KEYPAD && !USE_LORA_RADIO)
#error "Enable exactly one of USE_KEYPAD or USE_LORA_RADIO"
#endif

#define KEYPAD_ENABLED USE_KEYPAD
#define LORA_ENABLED USE_LORA_RADIO

#if LORA_ENABLED
// ESP32 VSPI default SPI (NodeMCU-32S): SCK/MISO/MOSI overlap keypad rows when
// USE_KEYPAD is true — keep keypad off for this wiring.
#define LORA_USE_VSPI true
#define LORA_SPI_SCK 18
#define LORA_SPI_MISO 19
#define LORA_SPI_MOSI 23
#define LORA_CS 5
#define LORA_RST 17
#define LORA_DIO0 16

#define LORA_FREQ_MHZ 868.0f
#define LORA_SYNC_WORD 0x12
#define LORA_TX_POWER_DBM 17
#define LORA_SPREADING_FACTOR 7
#define LORA_SIGNAL_BANDWIDTH 125E3
#define LORA_CODING_RATE 5
#define LORA_PREAMBLE_LENGTH 8
#define LORA_HEARTBEAT_SEC 60
#endif

#endif
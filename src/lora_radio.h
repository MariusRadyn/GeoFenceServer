#ifndef LORA_RADIO_H
#define LORA_RADIO_H

#include <Arduino.h>

extern bool loraRadioReady;

void loraGpioEarlyInit();
bool loraRadioInit();
bool loraRadioSend(const uint8_t* data, size_t len);
void loraRadioTask(void* parameter);

#endif
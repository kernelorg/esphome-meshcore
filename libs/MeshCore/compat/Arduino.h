// Arduino API subset used by the MeshCore sources, implemented on ESP-IDF.
// MeshCore includes <Arduino.h>; this header lets its files build unmodified without the Arduino core.
#pragma once

#include <stdint.h>
#include <stddef.h>
#include <stdlib.h>
#include <string.h>
#include <stdio.h>
#include <math.h>

#include "Stream.h"

#ifdef __cplusplus
extern "C" {
#endif

unsigned long millis(void);  // esp_timer, milliseconds since boot
unsigned long micros(void);
void delay(unsigned long ms);  // vTaskDelay
char *ltoa(long value, char *buf, int radix);  // not in newlib
char *ultoa(unsigned long value, char *buf, int radix);

#ifdef __cplusplus
}

// Debug output of MeshCore (MESH_DEBUG / MESH_PACKET_LOGGING) goes to the ESPHome log
extern Stream Serial;
#endif

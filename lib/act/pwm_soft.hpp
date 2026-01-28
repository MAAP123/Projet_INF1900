#pragma once
#include <stdint.h>

namespace pwm_soft {
  void init(uint16_t tickHz = 1000); // Timer0 CTC
  int  addChannel(volatile uint8_t* port, uint8_t bit); // returns channel id [0..7]
  void duty(uint8_t ch, uint8_t value); // 0..255
}

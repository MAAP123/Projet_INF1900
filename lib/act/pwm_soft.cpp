#define F_CPU 8000000L
#include "act/pwm_soft.hpp"
#include "core/timer.hpp"
#include <avr/interrupt.h>

static volatile uint8_t levels[8] = {0};
static volatile uint8_t pins_mask[8] = {0};
static volatile volatile uint8_t *ports[8] = {0};
static volatile uint8_t ch_count = 0;
static volatile uint8_t phase = 0;

ISR(TIMER0_COMPA_vect)
{
  uint8_t p = phase++;
  for (uint8_t i = 0; i < ch_count; i++)
  {
    if (!ports[i])
      continue;
    if (p < levels[i])
      *ports[i] |= pins_mask[i];
    else
      *ports[i] &= ~pins_mask[i];
  }
}

void pwm_soft::init(uint16_t tickHz)
{
  timer::setup(timer::Id::T0, timer::Mode::CTC);
  timer::setPrescaler(timer::Id::T0, 64);
  uint32_t ocr = (F_CPU / (64UL * tickHz)) - 1UL;
  if (ocr > 255)
    ocr = 255;
  timer::setCompareA(timer::Id::T0, (uint8_t)ocr);
  timer::enableCompareA(timer::Id::T0, true);
  sei();
}

int pwm_soft::addChannel(volatile uint8_t *port, uint8_t bit)
{
  if (ch_count >= 8)
    return -1;
  ports[ch_count] = port;
  pins_mask[ch_count] = (1u << bit);
  levels[ch_count] = 0;
  return ch_count++;
}
void pwm_soft::duty(uint8_t ch, uint8_t value)
{
  if (ch < ch_count)
    levels[ch] = value;
}

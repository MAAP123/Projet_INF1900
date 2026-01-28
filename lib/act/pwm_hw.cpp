#include "pwm_hw.hpp"
#include "core/gpio.hpp"
#include "core/timer.hpp"
#include <avr/io.h>

using namespace pwm_hw;
using timer::Id;
using timer::Mode;

static void set_ddr_for_channel(Chan c)
{
  using namespace gpio;
  switch (c)
  {
  case Chan::OC0A:
    make(Port::B, 3).modeOutput(); // PB3 (Correct for 324PA)
    break;
  case Chan::OC0B:
    make(Port::B, 4).modeOutput(); // PB4 (Correct for 324PA)
    break;
  case Chan::OC1A:
    make(Port::D, 5).modeOutput(); // PD5 is the physical pin for OC1A
    break;
  case Chan::OC1B:
    make(Port::D, 4).modeOutput(); // PD4 is the physical pin for OC1B
    break;
  case Chan::OC2A:
    make(Port::D, 7).modeOutput(); // PD7
    break;
  case Chan::OC2B:
    make(Port::D, 6).modeOutput(); // PD6
    break;
  }
}

void pwm_hw::initFastPWM(Chan c, uint16_t top, uint16_t presc)
{
  set_ddr_for_channel(c);
  switch (c)
  {
  case Chan::OC0A:
    timer::setup(Id::T0, Mode::FastPWM);
    timer::setPrescaler(Id::T0, presc);
    TCCR0A |= (1 << COM0A1);
    break;
  case Chan::OC0B:
    timer::setup(Id::T0, Mode::FastPWM);
    timer::setPrescaler(Id::T0, presc);
    TCCR0A |= (1 << COM0B1);
    break;
  case Chan::OC1A:
    timer::setup(Id::T1, Mode::FastPWM);
    timer::setTop(Id::T1, top);
    timer::setPrescaler(Id::T1, presc);
    TCCR1A |= (1 << COM1A1);
    break;
  case Chan::OC1B:
    timer::setup(Id::T1, Mode::FastPWM);
    timer::setTop(Id::T1, top);
    timer::setPrescaler(Id::T1, presc);
    TCCR1A |= (1 << COM1B1);
    break;
  case Chan::OC2A:
    timer::setup(Id::T2, Mode::FastPWM);
    timer::setPrescaler(Id::T2, presc);
    TCCR2A |= (1 << COM2A1);
    break;
  case Chan::OC2B:
    timer::setup(Id::T2, Mode::FastPWM);
    timer::setPrescaler(Id::T2, presc);
    TCCR2A |= (1 << COM2B1);
    break;
  }
}

void pwm_hw::duty(Chan c, uint8_t value)
{
  switch (c)
  {
  case Chan::OC0A:
    OCR0A = (uint8_t)value;
    break;
  case Chan::OC0B:
    OCR0B = (uint8_t)value;
    break;
  case Chan::OC1A:
    OCR1A = value;
    break;
  case Chan::OC1B:
    OCR1B = value;
    break;
  case Chan::OC2A:
    OCR2A = (uint8_t)value;
    break;
  case Chan::OC2B:
    OCR2B = (uint8_t)value;
    break;
  }
}

#include "led.hpp"

using namespace led;

void LedBi::init() const
{
  red.modeOutput();
  green.modeOutput();
  turnOff();
}

void LedBi::redOn() const
{
  red.high();
  green.low();
}

void LedBi::greenOn() const
{
  green.high();
  red.low();
}

void LedBi::amberStep() const
{
  greenOn();
  clk::ms(8);
  redOn();
  clk::ms(2);
}

void LedBi::blinkGreen(uint16_t cycles, uint16_t totalMs) const
{
  uint16_t msPerCycle = totalMs / cycles;
  uint16_t halfCycle = msPerCycle / 2;

  for (uint16_t i = 0; i < cycles; i++)
  {
    greenOn();
    for (uint16_t t = 0; t < halfCycle; t++)
      clk::ms(1);

    turnOff();
    for (uint16_t t = 0; t < halfCycle; t++)
      clk::ms(1);
  }
}

void LedBi::blinkRed(uint16_t cycles, uint16_t totalMs) const
{
  uint16_t msPerCycle = totalMs / cycles;
  uint16_t halfCycle = msPerCycle / 2;

  for (uint16_t i = 0; i < cycles; i++)
  {
    redOn();
    for (uint16_t t = 0; t < halfCycle; t++)
      clk::ms(1);

    turnOff();
    for (uint16_t t = 0; t < halfCycle; t++)
      clk::ms(1);
  }
}

void LedBiFade::init(uint16_t top, uint16_t prescaler)
{
  pwm_hw::initFastPWM(chGreen, top, prescaler);
  pwm_hw::initFastPWM(chRed, top, prescaler);
  turnOff();
}

void LedBiFade::setGreen(uint8_t level)
{
  pwm_hw::duty(chGreen, level);
}

void LedBiFade::setRed(uint8_t level)
{
  pwm_hw::duty(chRed, level);
}

void LedBiFade::turnOff()
{
  pwm_hw::duty(chGreen, 0);
  pwm_hw::duty(chRed, 0);
}

void LedBiFade::fadeGreenToRed(uint16_t durationMs)
{
  uint16_t steps = 255;
  uint16_t delayPerStep = durationMs / steps;

  for (uint16_t i = 0; i <= 255; i++)
  {
    pwm_hw::duty(chGreen, 255 - i); // Diminue vert
    pwm_hw::duty(chRed, i);         // Augmente rouge
    clk::ms(delayPerStep);
  }
}

void LedBiFade::fadeRedToGreen(uint16_t durationMs)
{
  uint16_t steps = 255;
  uint16_t delayPerStep = durationMs / steps;

  for (uint16_t i = 0; i <= 255; i++)
  {
    pwm_hw::duty(chRed, 255 - i);
    pwm_hw::duty(chGreen, i);
    clk::ms(delayPerStep);
  }
}

void LedBiFade::setMix(uint8_t redAmount)
{
  pwm_hw::duty(chRed, redAmount);
  pwm_hw::duty(chGreen, 255 - redAmount);
}

void LedBiFade::turnRedOn()
{
  pwm_hw::duty(chRed, 255);
  pwm_hw::duty(chGreen, 0);
  
}

void LedBiFade::turnGreenOn()
{
  pwm_hw::duty(chRed, 0);
  pwm_hw::duty(chGreen, 255);
  
}
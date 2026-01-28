#include "hbridge.hpp"

using namespace hbridge;
using namespace gpio;
using pwm_hw::duty;

Motor::Motor(gpio::Pin directionPin, pwm_hw::Chan pwmChannel)
    : dir(directionPin), pwm(pwmChannel)
{
  dir.modeOutput();
  duty(pwm, 0);
  dir.low(); 
}

void Motor::forward(uint8_t speed)
{
  dir.low();
  duty(pwm, speed);
}

void Motor::reverse(uint8_t speed)
{
  dir.high();
  duty(pwm, speed);
}

void Motor::stop()
{
  duty(pwm, 0);
  dir.low();
}

void Motor::brake()
{
  stop();
}
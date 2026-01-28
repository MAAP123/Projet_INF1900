#include "button.hpp"
#include <avr/io.h>
#include <avr/interrupt.h>

using namespace button;

volatile bool Button::interruptTriggered = false;

Button::Button(gpio::Pin p)
    : pin(p)
{
  pin.modeInput();
}

bool Button::update()
{
  bool raw = pin.read();
  if (raw != state)
  {
    if (++counter >= 5) // debounce 5ms
    {
      state = raw;
      counter = 0;
      return state;
    }
  }
  else
  {
    counter = 0;
  }
  return false;
}

void Button::enableInterrupt(InterruptMode mode)
{
  switch (mode)
  {
  case InterruptMode::FALLING_EDGE:
    EICRA = (EICRA & ~(1 << ISC00)) | (1 << ISC01);
    break;
  case InterruptMode::RISING_EDGE:
    EICRA |= (1 << ISC01) | (1 << ISC00);
    break;
  }

  EIMSK |= (1 << INT0);

  sei();
}

ISR(INT0_vect)
{
  Button::interruptTriggered = true;
}

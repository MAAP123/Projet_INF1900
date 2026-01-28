#include "gpio.hpp"

using namespace gpio;

Pin gpio::make(Port p, uint8_t bit)
{
  switch (p)
  {
  case Port::A:
    return Pin{&DDRA, &PORTA, &PINA, bit};
  case Port::B:
    return Pin{&DDRB, &PORTB, &PINB, bit};
  case Port::C:
    return Pin{&DDRC, &PORTC, &PINC, bit};
  default:
    return Pin{&DDRD, &PORTD, &PIND, bit};
  }
}

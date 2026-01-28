#include "timer.hpp"

using namespace timer;

static void set_presc_T0(uint16_t d)
{
  TCCR0B &= ~((1 << CS02) | (1 << CS01) | (1 << CS00));
  switch (d)
  {
  case 1:
    TCCR0B |= (1 << CS00);
    break;
  case 8:
    TCCR0B |= (1 << CS01);
    break;
  case 64:
    TCCR0B |= (1 << CS01) | (1 << CS00);
    break;
  case 256:
    TCCR0B |= (1 << CS02);
    break;
  case 1024:
    TCCR0B |= (1 << CS02) | (1 << CS00);
    break;
  }
}
static void set_presc_T1(uint16_t d)
{
  TCCR1B &= ~((1 << CS12) | (1 << CS11) | (1 << CS10));
  switch (d)
  {
  case 1:
    TCCR1B |= (1 << CS10);
    break;
  case 8:
    TCCR1B |= (1 << CS11);
    break;
  case 64:
    TCCR1B |= (1 << CS11) | (1 << CS10);
    break;
  case 256:
    TCCR1B |= (1 << CS12);
    break;
  case 1024:
    TCCR1B |= (1 << CS12) | (1 << CS10);
    break;
  }
}
static void set_presc_T2(uint16_t d)
{
  TCCR2B &= ~((1 << CS22) | (1 << CS21) | (1 << CS20));
  switch (d)
  {
  case 1:
    TCCR2B |= (1 << CS20);
    break;
  case 8:
    TCCR2B |= (1 << CS21);
    break;
  case 32:
    TCCR2B |= (1 << CS21) | (1 << CS20);
    break;
  case 64:
    TCCR2B |= (1 << CS22);
    break;
  case 128:
    TCCR2B |= (1 << CS22) | (1 << CS20);
    break;
  case 256:
    TCCR2B |= (1 << CS22) | (1 << CS21);
    break;
  case 1024:
    TCCR2B |= (1 << CS22) | (1 << CS21) | (1 << CS20);
    break;
  }
}

void timer::setup(Id t, Mode m)
{
  switch (t)
  {
  case Id::T0:
    TCCR0B &= ~(1 << WGM02);
    if (m == Mode::Normal)
    {
    }
    else if (m == Mode::CTC)
    {
      TCCR0B |= (1 << WGM02);
      TCCR0A |= (1 << WGM01);
    }
    else if (m == Mode::FastPWM)
    {
      TCCR0A |= (1 << WGM01) | (1 << WGM00);
    }
    else
    { // PhaseCorrectPWM
      TCCR0A |= (1 << WGM00);
    }
    break;
  case Id::T1:
    TCCR1B &= ~((1 << WGM13) | (1 << WGM12));
    if (m == Mode::Normal)
    {
    }
    else if (m == Mode::CTC)
    {
      TCCR1B |= (1 << WGM12); // OCR1A top
    }
    else if (m == Mode::FastPWM)
    {
      TCCR1A |= (1 << WGM11);
      TCCR1B |= (1 << WGM12) | (1 << WGM13);
    }
    else
    {
      TCCR1A |= (1 << WGM11);
      TCCR1B |= (1 << WGM13);
    }
    break;
  case Id::T2:
    TCCR2B &= ~((1 << WGM22));
    if (m == Mode::Normal)
    {
    }
    else if (m == Mode::CTC)
    {
      TCCR2A |= (1 << WGM21);
    }
    else if (m == Mode::FastPWM)
    {
      TCCR2A |= (1 << WGM21) | (1 << WGM20);
    }
    else
    {
      TCCR2A |= (1 << WGM20);
    }
    break;
  }
}

void timer::setTop(Id t, uint16_t top)
{
  if (t == Id::T1)
  {
    ICR1 = top;
  }
  else if (t == Id::T0)
  {
    OCR0A = (uint8_t)top;
  }
  else
  {
    OCR2A = (uint8_t)top;
  }
}

void timer::setPrescaler(Id t, uint16_t d)
{
  if (t == Id::T0)
    set_presc_T0(d);
  else if (t == Id::T1)
    set_presc_T1(d);
  else
    set_presc_T2(d);
}

void timer::enableCompareA(Id t, bool en)
{
  if (t == Id::T0)
  {
    if (en)
      TIMSK0 |= (1 << OCIE0A);
    else
      TIMSK0 &= ~(1 << OCIE0A);
  }
  else if (t == Id::T1)
  {
    if (en)
      TIMSK1 |= (1 << OCIE1A);
    else
      TIMSK1 &= ~(1 << OCIE1A);
  }
  else
  {
    if (en)
      TIMSK2 |= (1 << OCIE2A);
    else
      TIMSK2 &= ~(1 << OCIE2A);
  }
}

void timer::setCompareA(Id t, uint16_t value)
{
  if (t == Id::T0)
    OCR0A = (uint8_t)value;
  else if (t == Id::T1)
    OCR1A = value;
  else
    OCR2A = (uint8_t)value;
}
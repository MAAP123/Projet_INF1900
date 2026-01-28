#include "uart.hpp"
#include <avr/io.h>

static void set_baud(uint32_t baud)
{
  uint32_t ubrr = (F_CPU / (16UL * baud)) - 1UL;
  UBRR0H = (uint8_t)(ubrr >> 8);
  UBRR0L = (uint8_t)(ubrr & 0xFF);
}

void uart::init(uint32_t baud)
{
  set_baud(baud);
  UCSR0C = (1 << UCSZ01) | (1 << UCSZ00); // 8N1
  UCSR0B = (1 << TXEN0) | (1 << RXEN0);   // TX + RX
}

bool uart::txReady() { return (UCSR0A & (1 << UDRE0)); }

void uart::putc(char c)
{
  while (!txReady())
  {
  }
  UDR0 = c;
}

void uart::puts(const char *s)
{
  while (*s)
    putc(*s++);
}

bool uart::rxReady() { return (UCSR0A & (1 << RXC0)); }

char uart::getc()
{
  while (!rxReady())
  {
  }
  return UDR0;
}
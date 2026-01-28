/*
 * Noms: Arij Aboutajeddine, Jean Paul Ardo, Mouhammad Al Amine Pouye, Fatima Chourifi
 * Section: 03
 * Équipe: 5355
 * Fichier: uart.hpp
 *
 * Description: Interface de communication série asynchrone (UART).
 * Permet l'initialisation la transmission et la réception
 * de caractères via le périphérique USART0 du microcontrôleur.
 *
 * Identifications matérielles:
 * - USART0 (Universal Synchronous and Asynchronous Receiver and Transmitter)
 * - Pin RX (Réception) : Port D, Pin 0
 * - Pin TX (Transmission) : Port D, Pin 1
 */

#pragma once

#include <stdint.h>

namespace uart
{
  void init(uint32_t baud = 2400);

  bool txReady();
  void putc(char c);
  void puts(const char *s);

  bool rxReady();
  char getc();
}

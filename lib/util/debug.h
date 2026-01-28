/*
 * Noms: Arij Aboutajeddine, Jean Paul Ardo, Mouhammad Al Amine Pouye, Fatima Chourifi
 * Section: 03
 * Équipe: 5355
 * Fichier: debug.h
 *
 * Description: Macros utilitaires pour le débogage via la communication série.
 * Définit DEBUG_PRINT et DEBUG_PRINTLN qui envoient des chaînes de caractères
 * sur l'UART uniquement si la macro de compilation `DEBUG` est définie.
 *
 * Identifications matérielles:
 * - UART0 (Port D, Pin 0 [RX] et Pin 1 [TX])
 */

#pragma once

#include "io/uart.hpp"

#ifdef DEBUG
#define DEBUG_PRINT(s) \
  do                   \
  {                    \
    uart::puts(s);     \
  } while (0)
#define DEBUG_PRINTLN(s) \
  do                     \
  {                      \
    uart::puts(s);       \
    uart::puts("\r\n");  \
  } while (0)
#else
#define DEBUG_PRINT(s) \
  do                   \
  {                    \
  } while (0)
#define DEBUG_PRINTLN(s) \
  do                     \
  {                      \
  } while (0)
#endif

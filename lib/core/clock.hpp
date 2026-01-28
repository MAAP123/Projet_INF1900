/*
 * Noms: Arij Aboutajeddine, Jean Paul Ardo, Mouhammad Al Amine Pouye, Fatima Chourifi
 * Section: 03
 * Équipe: 5355
 * Fichier: clock.hpp
 *
 * Description: Fonctions utilitaires pour la gestion du temps (délais bloquants).
 * Fournit des délais en millisecondes et microsecondes basés sur la fréquence CPU.
 *
 * Identifications matérielles:
 * - Oscillateur système (F_CPU 8MHz par défaut)
 */

#pragma once

#ifndef F_CPU
#define F_CPU 8000000UL
#endif

#include <avr/io.h>
#include <util/delay.h>
#include <stdint.h>

namespace clk
{
  inline void ms(uint16_t t)
  {
    while (t--)
      _delay_ms(1);
  }
  inline void us(uint16_t t)
  {
    while (t--)
      _delay_us(1);
  }
}

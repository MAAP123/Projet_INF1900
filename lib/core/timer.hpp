/*
 * Noms: Arij Aboutajeddine, Jean Paul Ardo, Mouhammad Al Amine Pouye, Fatima Chourifi
 * Section: 03
 * Équipe: 5355
 * Fichier: timer.hpp
 *
 * Description: Pilote de bas niveau pour la configuration des Timers matériels de l'AVR.
 * Permet d'initialiser les modes (Normal, CTC, FastPWM), de régler les prescalers
 * et de configurer les valeurs de comparaison (OCRnx) et les interruptions associées.
 *
 * Identifications matérielles:
 * - Timer 0 (8 bits) : Utilisé pour les Moteurs (Roues)
 * - Timer 1 (16 bits) : Utilisé pour le Buzzer
 * - Timer 2 (8 bits) : Utilisé pour la LED (Fade)
 */

#pragma once

#include <avr/io.h>
#include <stdint.h>

namespace timer
{
  enum class Id : uint8_t
  {
    T0,
    T1,
    T2
  };
  enum class Mode : uint8_t
  {
    Normal,
    CTC,
    FastPWM,
    PhaseCorrectPWM
  };

  void setup(Id t, Mode m);
  void setTop(Id t, uint16_t top);
  void setPrescaler(Id t, uint16_t div);
  void enableCompareA(Id t, bool en);
  void setCompareA(Id t, uint16_t value);
}

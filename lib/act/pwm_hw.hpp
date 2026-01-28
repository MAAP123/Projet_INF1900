/*
 * Noms: Arij Aboutajeddine, Jean Paul Ardo, Mouhammad Al Amine Pouye, Fatima Chourifi
 * Section: 03
 * Équipe: 5355
 * Fichier: pwm_hw.hpp
 *
 * Description: Couche d'abstraction matérielle pour la génération de signaux PWM (Fast PWM).
 * Configure les registres des Timers 0, 1 et 2 pour piloter les broches de sortie.
 *
 * Identifications matérielles:
 * - Timer 0 (8 bits) : OC0A (PB3), OC0B (PB4)
 * - Timer 1 (16 bits) : OC1A (PD5), OC1B (PD4)
 * - Timer 2 (8 bits) : OC2A (PD7), OC2B (PD6)
 */

#pragma once

#include <stdint.h>

namespace pwm_hw
{
  enum class Chan
  {
    OC0A,
    OC0B,
    OC1A,
    OC1B,
    OC2A,
    OC2B
  };
  void initFastPWM(Chan c, uint16_t top, uint16_t prescaler);
  void duty(Chan c, uint8_t value);
}

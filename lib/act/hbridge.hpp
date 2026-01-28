/*
 * Noms: Arij Aboutajeddine, Jean Paul Ardo, Mouhammad Al Amine Pouye, Fatima Chourifi
 * Section: 03
 * Équipe: 5355
 * Fichier: hbridge.hpp
 *
 * Description: Classe représentant un moteur DC piloté par un pont en H.
 * Associe une broche numérique pour la direction et un canal PWM pour la vitesse.
 *
 * Identifications matérielles:
 * - 1 Pin GPIO (Direction) par moteur
 * - 1 Canal PWM (Vitesse) par moteur (Timer 0 généralement)
 */

#pragma once

#include <stdint.h>
#include "core/gpio.hpp"
#include "pwm_hw.hpp"

namespace hbridge
{
  struct Motor
  {
    gpio::Pin dir;
    pwm_hw::Chan pwm;

    Motor(gpio::Pin directionPin, pwm_hw::Chan pwmChannel);

    void forward(uint8_t speed);
    void reverse(uint8_t speed);
    void stop();
    void brake();
  };
}
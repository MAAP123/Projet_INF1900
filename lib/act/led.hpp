/*
 * Noms: Arij Aboutajeddine, Jean Paul Ardo, Mouhammad Al Amine Pouye, Fatima Chourifi
 * Section: 03
 * Équipe: 5355
 * Fichier: led.hpp
 *
 * Description: Interface de contrôle pour les DELs.
 * - LedBi : Contrôle numérique (On/Off/Clignotement) d'une DEL bicolore via GPIO.
 * - LedBiFade : Contrôle analogique (PWM) permettant les transitions douces (fade).
 *
 * Identifications matérielles:
 * - Port A (Pin 0 et 1) pour le contrôle standard (LedBi)
 * - Canaux PWM associés (OC2A, OC2B) pour le contrôle progressif (LedBiFade)
 */

#pragma once

#include <stdint.h>
#include "pwm_hw.hpp"
#include "core/gpio.hpp"
#include "core/clock.hpp"

namespace led
{
  struct LedPwm
  {
    pwm_hw::Chan ch;

    inline void set(uint8_t level)
    {
      pwm_hw::duty(ch, level);
    }
  };

  struct LedBi
  {
    gpio::Pin red;
    gpio::Pin green;

    void init() const;

    inline void turnOff() const
    {
      red.low();
      green.low();
    }

    void redOn() const;
    void greenOn() const;

    void amberStep() const;

    void blinkGreen(uint16_t cycles, uint16_t totalMs) const;
    void blinkRed(uint16_t cycles, uint16_t totalMs) const;
  };

  inline LedBi makeLedBi(gpio::Pin redPin, gpio::Pin greenPin)
  {
    return LedBi{redPin, greenPin};
  }

  struct LedBiFade
  {
    pwm_hw::Chan chGreen;
    pwm_hw::Chan chRed;

    void init(uint16_t top = 255, uint16_t prescaler = 1);

    void setGreen(uint8_t level);
    void setRed(uint8_t level);


    void turnOff();

    void fadeGreenToRed(uint16_t durationMs);
    void fadeRedToGreen(uint16_t durationMs);

    void setMix(uint8_t redAmount);
    void turnRedOn();
    void turnGreenOn();
  };

  inline LedBiFade makeLedBiFade(pwm_hw::Chan greenCh, pwm_hw::Chan redCh)
  {
    return LedBiFade{greenCh, redCh};
  }
}

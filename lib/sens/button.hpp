/*
 * Noms: Arij Aboutajeddine, Jean Paul Ardo, Mouhammad Al Amine Pouye, Fatima Chourifi
 * Section: 03
 * Équipe: 5355
 * Fichier: button.hpp
 *
 * Description: Gestion du bouton-poussoir utilisateur avec anti-rebond logiciel.
 * Permet la lecture de l'état (appuyé/relâché) et la configuration d'interruptions
 * externes (INT0) sur fronts montants ou descendants.
 *
 * Identifications matérielles:
 * - Port D, Pin 2 (connecté à INT0 pour les interruptions)
 */

#pragma once

#include <stdint.h>
#include "core/gpio.hpp"

namespace button
{
  enum class InterruptMode : uint8_t
  {
    RISING_EDGE,
    FALLING_EDGE
  };

  class Button
  {
  public:
    Button(gpio::Pin p);

    bool update();

    void enableInterrupt(InterruptMode mode);

    volatile static bool interruptTriggered;

  private:
    gpio::Pin pin;
    bool state = false;
    uint8_t counter = 0;
  };
}
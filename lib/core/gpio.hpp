/*
 * Noms: Arij Aboutajeddine, Jean Paul Ardo, Mouhammad Al Amine Pouye, Fatima Chourifi
 * Section: 03
 * Équipe: 5355
 * Fichier: gpio.hpp
 *
 * Description: Abstraction logicielle pour le contrôle des Entrées/Sorties.
 * Définit la structure `Pin` et l'énumération `Port` pour manipuler facilement
 * les registres DDRx, PORTx et PINx (configuration en entrée/sortie, lecture, écriture).
 *
 * Identifications matérielles:
 * - Ports du microcontrôleur (Port A, B, C, D)
 */

#pragma once

#include <avr/io.h>
#include <stdint.h>

namespace gpio
{
  enum class Port : uint8_t
  {
    A,
    B,
    C,
    D
  };

  struct Pin
  {
    volatile uint8_t *ddr;
    volatile uint8_t *port;
    volatile uint8_t *pin;
    uint8_t bit;
    inline void modeOutput() const { *ddr |= (1u << bit); }
    inline void modeInput() const { *ddr &= ~(1u << bit); }
    inline void high() const { *port |= (1u << bit); }
    inline void low() const { *port &= ~(1u << bit); }
    inline void toggle() const { *pin |= (1u << bit); }
    inline bool read() const { return (*pin & (1u << bit)) != 0; }
  };

  Pin make(Port p, uint8_t bit);
}

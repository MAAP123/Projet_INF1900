/*
 * Noms: Arij Aboutajeddine, Jean Paul Ardo, Mouhammad Al Amine Pouye, Fatima Chourifi
 * Section: 03
 * Équipe: 5355
 * Fichier: pid.hpp
 *
 * Description: Implémentation d'un correcteur PID (Proportionnel, Intégral, Dérivé).
 * Définit la structure `Controller` et la méthode `step` pour calculer la commande
 * de correction en fonction de l'erreur mesurée.
 *
 * Identifications matérielles:
 * - Indépendant du matériel
 */

#pragma once

#include <stdint.h>

namespace pid
{
  struct Q8_8
  {
    int16_t v;
  };
  constexpr Q8_8 q(double k) { return Q8_8{(int16_t)(k * 256.0)}; }
  inline int16_t mul(Q8_8 a, int16_t x) { return (int16_t)((int32_t)a.v * x >> 8); }

  struct Controller
  {
    Q8_8 Kp, Ki, Kd;
    int16_t i{0}, prev{0}, outMin{-255}, outMax{255};
    int16_t step(int16_t setpoint, int16_t meas);
  };
}

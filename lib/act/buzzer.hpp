/*
 * Noms: Arij Aboutajeddine, Jean Paul Ardo, Mouhammad Al Amine Pouye, Fatima Chourifi
 * Section: 03
 * Équipe: 5355
 * Fichier: buzzer.hpp
 *
 * Description: Module de contrôle du buzzer piézoélectrique. Utilise le Timer 1 en mode
 * CTC (Clear Timer on Compare Match) pour générer des fréquences précises.
 * Contient également la routine sonore spécifique pour la détection de poteau.
 *
 * Identifications matérielles:
 * - Timer 1 (16 bits)
 * - Sortie PWM/Fréquence : OC1A (Port D, Pin 5)
 * - Pin de référence (masse virtuelle ou contrôle) : Port D, Pin 4
 */

#pragma once

#include <stdint.h>
#include "sens/infraredDetector.hpp"

namespace buzzer
{
  void init();
  void tone(uint16_t hz);
  void stop();

  void piezoSymbolRoutineWhenObstacle(ir_detector::InfraredDetector &sensor);
}
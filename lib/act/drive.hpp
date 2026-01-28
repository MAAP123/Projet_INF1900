/*
 * Noms: Arij Aboutajeddine, Jean Paul Ardo, Mouhammad Al Amine Pouye, Fatima Chourifi
 * Section: 03
 * Équipe: 5355
 * Fichier: drive.hpp
 *
 * Description: Définit la classe DifferentialDrive pour le pilotage global du robot.
 * Gère les mouvements de base (avancer, reculer, tourner) via deux moteurs H-Bridge.
 * Intègre des manœuvres avancées : réalignement sur ligne (avec capteur MakerLine),
 * contournement de poteau (avec capteur IR) et chorégraphies d'aiguillage.
 *
 * Identifications matérielles:
 * - Moteurs DC (via module hbridge)
 * - Capteur suiveur de ligne (pour realignToCenter)
 * - Capteur Infrarouge (pour avoidPole)
 */

#pragma once

#include <stdint.h>
#include "hbridge.hpp"
#include "core/gpio.hpp"
#include "act/pwm_hw.hpp"
#include "sens/makerLine.hpp"

namespace drive
{
    struct DifferentialDrive
    {
        hbridge::Motor left;
        hbridge::Motor right;

        DifferentialDrive(gpio::Pin l_dir, pwm_hw::Chan l_pwm,
                          gpio::Pin r_dir, pwm_hw::Chan r_pwm);

        void moveForward(uint8_t d);
        void moveBackward(uint8_t d);
        void turnLeft(uint8_t d);
        void turnRight(uint8_t d);
        void stop();

        void switchChoregraphy(uint8_t speed, line_sensor::DigitalMakerLine &sensor);
        void realignToCenter(uint8_t speed, line_sensor::DigitalMakerLine &sensor);
        void realignSide(const char *direction, uint8_t speed, line_sensor::DigitalMakerLine &sensor);

        void avoidPole(uint8_t speed, line_sensor::DigitalMakerLine &sensor);

        void turnRightAngle(uint16_t angleDeg, uint8_t speed);
        void turnLeftAngle(uint16_t angleDeg, uint8_t speed);
    };
}
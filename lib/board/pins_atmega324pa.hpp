/*
 * Noms: Arij Aboutajeddine, Jean Paul Ardo, Mouhammad Al Amine Pouye, Fatima Chourifi
 * Section: 03
 * Équipe: 5355
 * Fichier: pins_atmega324pa.hpp
 *
 * Description: Fichier de configuration des broches (pinout) pour le robot basé sur l'ATmega324PA.
 * Définit les ports et les masques binaires pour les périphériques connectés.
 * Organisation des Timers selon la configuration matérielle :
 * - Timer 0 : Moteurs (PWM_LEFT, PWM_RIGHT)
 * - Timer 1 : Buzzer Piézo
 * - Timer 2 : LED Bicolore (Fade)
 *
 * Identifications matérielles:
 * - Microcontrôleur : ATMega324PA
 * - Ports utilisés :
 * - Port A : Capteurs MakerLine, Capteur IR
 * - Port B : Direction Moteurs, PWM Moteurs
 * - Port D : UART, Bouton, PWM Buzzer et LED
 */

#pragma once

#include "core/gpio.hpp"
#include "act/pwm_hw.hpp"

namespace board
{
    // LED
    constexpr gpio::Port LED_PORT = gpio::Port::D;
    constexpr uint8_t LED_GREEN_PIN = 6; // D6
    constexpr uint8_t LED_RED_PIN = 7;   // D7

    // Motors (H-bridge directions)
    constexpr gpio::Port MOTOR_PORT = gpio::Port::B;
    constexpr uint8_t R_DIR = 2; // PB2
    constexpr uint8_t L_DIR = 5; // PB5

    namespace pwm
    {
        constexpr pwm_hw::Chan OC0A = pwm_hw::Chan::OC0A; // PB3
        constexpr pwm_hw::Chan OC0B = pwm_hw::Chan::OC0B; // PB4
        constexpr pwm_hw::Chan OC1A = pwm_hw::Chan::OC1A; // PD5
        constexpr pwm_hw::Chan OC1B = pwm_hw::Chan::OC1B; // PD4
        constexpr pwm_hw::Chan OC2A = pwm_hw::Chan::OC2A; // PD6
        constexpr pwm_hw::Chan OC2B = pwm_hw::Chan::OC2B; // PD7
        constexpr pwm_hw::Chan PWM_LEFT = OC0B;
        constexpr pwm_hw::Chan PWM_RIGHT = OC0A;
    }

    namespace uart0
    {
        constexpr gpio::Port PORT = gpio::Port::D;
        constexpr uint8_t RX = 0; // PD0
        constexpr uint8_t TX = 1; // PD1
    }

    namespace user_button
    {
        constexpr gpio::Port PORT = gpio::Port::D;
        constexpr uint8_t PIN = 2; // PD2
    }

}

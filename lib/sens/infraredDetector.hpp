/*
 * Noms: Arij Aboutajeddine, Jean Paul Ardo, Mouhammad Al Amine Pouye, Fatima Chourifi
 * Section: 03
 * Équipe: 5355
 * Fichier: infraredDetector.hpp
 *
 * Description: Pilote pour le capteur de distance infrarouge (GP2Y0A21YK0F).
 * Utilise le convertisseur analogique-numérique (CAN/ADC) pour lire la tension
 * de sortie du capteur et la convertir en distance (cm) via une courbe de linéarisation.
 * Contient aussi la logique de détection de poteau et de vérification de chemin libre.
 *
 * Identifications matérielles:
 * - Convertisseur Analogique-Numérique (ADC)
 * - Canal ADC 6 (Port A, Pin 6)
 */

#pragma once

#include <stdint.h>

#include "core/gpio.hpp"
#include "core/clock.hpp"
#include "io/can.h"

namespace ir_detector
{
    class InfraredDetector
    {
    public:
        InfraredDetector();
        void sample();

        uint16_t readRaw10();

        uint8_t distanceCm();
        bool detect(uint8_t threshold_cm = 30);

        uint16_t lastRaw() const { return lastRaw_; }
        uint8_t lastDistance() const { return lastDistance_; }
        bool isAtTenInches() const;

        bool isAtFourInches() const;
        uint8_t progressTenToFourPct() const;

        bool polePresent() const;

        bool pathClear() const { return !polePresent(); }

        bool waitingForPathClear(uint16_t timeoutMs);

    private:
        void updatePoleStateFromRaw(uint16_t raw);

        can adc_;
        gpio::Pin pin_;

        static constexpr uint8_t ADC_CHANNEL = 6;
        static constexpr float VCC = 5.0f;
        static constexpr uint8_t MIN_CM = 10;
        static constexpr uint8_t MAX_CM = 80;

        static constexpr float A = 26.3f;
        static constexpr float B = 0.071f;
        static constexpr uint16_t RAW_4IN_MEAS_MIN = 310;
        static constexpr uint16_t RAW_4IN_MEAS_MAX = 320;
        static constexpr uint16_t RAW_10IN_MEAS_MIN = 79;
        static constexpr uint16_t RAW_10IN_MEAS_MAX = 88;

        static constexpr uint16_t RAW_4IN_NOM =
            (RAW_4IN_MEAS_MIN + RAW_4IN_MEAS_MAX) / 2;
        static constexpr uint16_t RAW_10IN_NOM =
            (RAW_10IN_MEAS_MIN + RAW_10IN_MEAS_MAX) / 2;

        static constexpr uint16_t RAW_4IN_TOL = 30;
        static constexpr uint16_t RAW_10IN_TOL = 15;
        static constexpr uint16_t RAW_4IN_MIN = RAW_4IN_NOM - RAW_4IN_TOL;
        static constexpr uint16_t RAW_4IN_MAX = RAW_4IN_NOM + RAW_4IN_TOL;
        static constexpr uint16_t RAW_10IN_MIN = RAW_10IN_NOM - RAW_10IN_TOL;
        static constexpr uint16_t RAW_10IN_MAX = RAW_10IN_NOM + RAW_10IN_TOL;

        static constexpr uint16_t RAW_MIN_PROG = RAW_10IN_MIN;
        static constexpr uint16_t RAW_MAX_PROG = RAW_4IN_MAX;

        static constexpr uint16_t RAW_POLE_PRESENT = RAW_10IN_MIN;
        static constexpr uint16_t RAW_POLE_CLEAR = RAW_10IN_MIN - 10;

        uint16_t lastRaw_ = 0;
        uint8_t lastDistance_ = MAX_CM;
        bool polePresent_ = false;
    };
}

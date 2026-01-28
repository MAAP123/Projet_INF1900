/*
 * Nom: Arij Aboutajeddine, Jean Paul Ardo, Mouhammad Al Amine Pouye, Fatima Chourifi
 * Section: 03, Équipe 5355
 * Fichier: symbol.hpp
 * Description: Détection de symboles avec anti-rebond (waitingForLineRelease).
 */

#pragma once

#include <stdint.h>
#include "sens/makerLine.hpp"
#include "act/drive.hpp"
#include "control/pid.hpp"

namespace symbol
{
    enum class Symbol : uint8_t
    {
        NONE,
        RECTANGLE,
        TRIANGLE,
        CIRCLE,
        SWITCH_LEFT,
        SWITCH_RIGHT
    };

    enum class State : uint8_t
    {
        FOLLOW_LINE,
        COUNTING,
        RECTANGLE_FINISH
    };

    class SymbolDetector
    {
    public:
        SymbolDetector();

        Symbol update(line_sensor::DigitalMakerLine &sensor,
                      drive::DifferentialDrive &robot,
                      pid::Controller &controller,
                      uint8_t baseSpeed,
                      uint8_t maxTurnSpeed);

        void reset();
        bool isScanning() const;

        State getState() const;
        Symbol getLastDetected() const;
        uint8_t getCounter() const;

        void setScanSpeed(uint8_t speed);
        void setCountDelay(uint8_t delayMs);

    private:
        State state_;
        uint8_t counter_;
        Symbol lastDetected_;
        bool lineCleared_;
        bool waitingForLineRelease_;

        uint8_t scanSpeed_;
        uint8_t countDelayMs_;

        static constexpr uint8_t CIRCLE_THRESHOLD = 61;
        static constexpr uint8_t TRIANGLE_MIN = 25;
        static constexpr uint8_t TRIANGLE_MAX = 60;
        static constexpr uint8_t RECTANGLE_SMALL_GAP_MAX = 15;
    };
}
/*
 * Noms: Arij Aboutajeddine, Jean Paul Ardo, Mouhammad Al Amine Pouye, Fatima Chourifi
 * Section: 03
 * Équipe: 5355
 * Fichier: makerLine.hpp
 *
 * Description: Pilote pour le module suiveur de ligne (Maker Line à 5 capteurs).
 * Lit l'état numérique des 5 capteurs infrarouges pour déterminer la position
 * relative de la ligne (Gauche, Centre, Droite, etc.) et détecter les intersections.
 *
 * Identifications matérielles:
 * - 5 broches GPIO configurées en entrée numérique (connectées aux sorties D1-D5 du module)
 */

#pragma once

#include <stdint.h>
#include "core/gpio.hpp"

namespace line_sensor
{
    class DigitalMakerLine
    {
    public:
        DigitalMakerLine(gpio::Pin d1,
                         gpio::Pin d2,
                         gpio::Pin d3,
                         gpio::Pin d4,
                         gpio::Pin d5);

        uint8_t readMask() const;

        inline bool trueCenter() const { return (readMask() & (1u << 2)); }

        enum class Position : uint8_t
        {
            NoLine,
            FarLeft,
            Left,
            Center,
            Right,
            FarRight,
            Cross
        };

        Position position() const;

    private:
        gpio::Pin d1_, d2_, d3_, d4_, d5_;
    };
}
/*
 * Noms: Arij Aboutajeddine, Jean Paul Ardo, Mouhammad Al Amine Pouye, Fatima Chourifi
 * Section: 03
 * Équipe: 5355
 * Fichier: followLine.hpp
 *
 * Description: Module de contrôle de haut niveau pour le suivi de ligne.
 * Logic: Differential Steering with High-Resolution Error to fix oscillation.
 */

#pragma once

#include <stdint.h>
#include <stdlib.h>
#include "sens/makerLine.hpp"
#include "act/drive.hpp"
#include "control/pid.hpp"
#include "core/clock.hpp"

namespace line_follow
{
    const float LEFT_TRIM = 0.9f;
    const float RIGHT_TRIM = 1.0f;

    inline int16_t errorFromMask(uint8_t m)
    {
        if ((m & 0x1F) == 0) return 0;

        const int16_t weights[5] = {-200, -100, 0, +100, +200};
        int32_t sum = 0;
        int16_t count = 0;

        for (int i = 0; i < 5; ++i)
        {
            if (m & (1u << i))
            {
                sum += weights[i];
                ++count;
            }
        }
        if (count == 0) return 0;
        
        return (int16_t)(sum / count);
    }

    enum class LastTurn { LEFT, RIGHT };

    inline void suivreLignePID(uint8_t mask,
                               drive::DifferentialDrive &robot,
                               pid::Controller &controller,
                               uint16_t baseSpeed,
                               uint16_t maxTurnSpeed)
    {
        static LastTurn lastDir = LastTurn::LEFT;
        if (mask == 0x00)
        {
            if (lastDir == LastTurn::LEFT) {
                robot.left.reverse(90);  
                robot.right.forward(90);
            } else {
                robot.left.forward(90);  
                robot.right.reverse(90);
            }
            return;
        }

        int16_t error = errorFromMask(mask);
        
        if (error < 0) lastDir = LastTurn::LEFT;
        if (error > 0) lastDir = LastTurn::RIGHT;
        int16_t u = controller.step(0, error);
        
        int16_t leftSpeed = (int16_t)baseSpeed - u;
        int16_t rightSpeed = (int16_t)baseSpeed + u;
        leftSpeed = (int16_t)(leftSpeed * LEFT_TRIM);
        rightSpeed = (int16_t)(rightSpeed * RIGHT_TRIM);

        if (leftSpeed >= 0)
        {
            if (leftSpeed > 255) leftSpeed = 255;
            robot.left.forward((uint8_t)leftSpeed);
        }
        else
        {
            int16_t revSpeed = -leftSpeed; 
            if (revSpeed > 255) revSpeed = 255;
            robot.left.reverse((uint8_t)revSpeed);
        }

        if (rightSpeed >= 0)
        {
            if (rightSpeed > 255) rightSpeed = 255;
            robot.right.forward((uint8_t)rightSpeed);
        }
        else
        {
            int16_t revSpeed = -rightSpeed;
            if (revSpeed > 255) revSpeed = 255;
            robot.right.reverse((uint8_t)revSpeed);
        }
    }
}
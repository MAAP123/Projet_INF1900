#include "drive.hpp"
#include "core/clock.hpp"
#include "sens/makerLine.hpp"
#include <string.h>

using namespace drive;
using namespace hbridge;
using namespace line_sensor;

constexpr uint16_t DEG_15_MS = 600;
constexpr uint16_t DEG_30_MS_LEFT = 920;
constexpr uint16_t DEG_30_MS_RIGHT = 900;
constexpr uint16_t CHOREO_PAUSE_MS = 1000;

DifferentialDrive::DifferentialDrive(gpio::Pin l_dir, pwm_hw::Chan l_pwm,
                                     gpio::Pin r_dir, pwm_hw::Chan r_pwm)
    : left(l_dir, l_pwm), right(r_dir, r_pwm)
{
}

inline uint8_t getBoostedSpeed(uint8_t speed)
{
    int boosted = speed + 5;
    if (boosted > 255)
        return 255;
    return (uint8_t)boosted;
}

void DifferentialDrive::moveForward(uint8_t d)
{
    left.forward(d);
    right.forward(getBoostedSpeed(d));
}

void DifferentialDrive::moveBackward(uint8_t d)
{
    left.reverse(d);
    right.reverse(getBoostedSpeed(d));
}

void DifferentialDrive::turnLeft(uint8_t d)
{
    left.reverse(255);
    right.forward(255);
    clk::ms(1);
    left.reverse(getBoostedSpeed(d));
    right.forward(d);
}

void DifferentialDrive::turnRight(uint8_t d)
{
    left.forward(getBoostedSpeed(d));
    right.reverse(d);
}

void DifferentialDrive::stop()
{
    left.stop();
    right.stop();
}

void DifferentialDrive::turnRightAngle(uint16_t angleDeg, uint8_t speed)
{
    uint16_t duration = 0;
    if (angleDeg == 15)
        duration = DEG_15_MS;
    else if (angleDeg == 30)
        duration = DEG_30_MS_RIGHT;

    if (duration > 0)
    {
        turnRight(speed);
        clk::ms(duration);
        stop();
    }
}

void DifferentialDrive::turnLeftAngle(uint16_t angleDeg, uint8_t speed)
{
    uint16_t duration = 0;
    if (angleDeg == 15)
        duration = DEG_15_MS;
    else if (angleDeg == 30)
        duration = DEG_30_MS_LEFT;

    if (duration > 0)
    {
        turnLeft(speed);
        clk::ms(duration);
        stop();
    }
}

void DifferentialDrive::realignToCenter(uint8_t speed, DigitalMakerLine &sensor)
{
    if (sensor.trueCenter())
    {
        stop();
        return;
    }

    DigitalMakerLine::Position pos = sensor.position();
    bool turnLeftRequired = (pos == DigitalMakerLine::Position::Left ||
                             pos == DigitalMakerLine::Position::FarLeft);
    (void)turnLeftRequired;

    if (sensor.readMask() == 0)
    {
        int timeout = 0;
        turnLeft(speed);

        while (sensor.readMask() == 0 && timeout < 3000)
        {
            clk::ms(1);
            timeout++;
        }

        if (sensor.readMask() == 0)
        {
            timeout = 0;
            turnRight(speed);
            while (sensor.readMask() == 0 && timeout < 6000)
            {
                clk::ms(1);
                timeout++;
            }
        }
    }

    while (!sensor.trueCenter())
    {
        DigitalMakerLine::Position currentPos = sensor.position();
        if (currentPos == DigitalMakerLine::Position::Left || currentPos == DigitalMakerLine::Position::FarLeft)
            turnLeft(speed);
        else
            turnRight(speed);

        clk::ms(1);

        if (sensor.readMask() == 0)
            break;
    }

    stop();
}

void DifferentialDrive::realignSide(const char *direction, uint8_t speed, DigitalMakerLine &sensor)
{
    bool goLeft = (strcmp(direction, "left") == 0);
    while (!sensor.trueCenter())
    {
        if (goLeft)
        {
            turnLeft(speed);
        }
        else
        {
            turnRight(speed);
        }

        clk::ms(1);
        if (sensor.readMask() == 0)
            break;
    }

    uint16_t timeout = 0;
    while (!sensor.trueCenter() && timeout < 3000)
    {
        clk::ms(1);
        timeout++;
    }

    stop();
}

void DifferentialDrive::switchChoregraphy(uint8_t speed, DigitalMakerLine &sensor)
{
    left.stop();

    right.forward(255);
    clk::ms(15);

    right.forward(speed);
    clk::ms(DEG_15_MS);

    stop();
    clk::ms(CHOREO_PAUSE_MS);

    realignSide("right", speed, sensor);

    right.stop();

    left.forward(255);
    clk::ms(15);

    left.forward(speed);
    clk::ms(DEG_15_MS);

    stop();
    clk::ms(CHOREO_PAUSE_MS);

    realignSide("left", speed, sensor);

    left.stop();

    right.forward(255);
    clk::ms(15);

    right.forward(speed);
    clk::ms(DEG_15_MS);

    stop();
    clk::ms(CHOREO_PAUSE_MS);

    realignSide("right", speed, sensor);
}

void DifferentialDrive::avoidPole(uint8_t speed, line_sensor::DigitalMakerLine &sensor)
{
    turnLeft(speed);
    clk::ms(DEG_30_MS_LEFT * 0.85);

    moveForward(255);
    clk::ms(50);
    moveForward(speed + 20);
    clk::ms(1500);

    uint8_t innerSpeed = speed;
    uint8_t outerSpeed = speed + 60;

    if (outerSpeed < innerSpeed)
        outerSpeed = 255;

    left.forward(outerSpeed);
    right.forward(innerSpeed);

    clk::ms(300);

    uint16_t timeout = 0;
    while (sensor.readMask() == 0 && timeout < 8000)
    {
        clk::ms(1);
        timeout++;
    }

    stop();
    clk::ms(100);

    realignToCenter(speed, sensor);
}
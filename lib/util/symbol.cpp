#include "symbol.hpp"
#include "control/followLine.hpp"
#include "core/clock.hpp"
#include "io/uart.hpp"
#include <stdlib.h>

using namespace symbol;

SymbolDetector::SymbolDetector()
    : state_(State::FOLLOW_LINE),
      counter_(0),
      lastDetected_(Symbol::NONE),
      lineCleared_(false),
      waitingForLineRelease_(false),
      scanSpeed_(80),
      countDelayMs_(20)
{
}

Symbol SymbolDetector::update(line_sensor::DigitalMakerLine &sensor,
                              drive::DifferentialDrive &robot,
                              pid::Controller &controller,
                              uint8_t baseSpeed,
                              uint8_t maxTurnSpeed)
{
    uint8_t mask = sensor.readMask();
    bool isLine = (mask & 0x1F) == 0x1F;

    switch (state_)
    {
    case State::FOLLOW_LINE:
        if (isLine && !waitingForLineRelease_)
        {
            state_ = State::COUNTING;
            counter_ = 0;
            lineCleared_ = false;
        }
        else
        {
            if (!isLine)
                waitingForLineRelease_ = false;
            line_follow::suivreLignePID(mask, robot, controller, baseSpeed, maxTurnSpeed);
        }
        break;

    case State::COUNTING:
        robot.moveForward(scanSpeed_);
        clk::ms(countDelayMs_);

        mask = sensor.readMask();
        isLine = (mask & 0x1F) == 0x1F;

        if (!lineCleared_ && sensor.position() != line_sensor::DigitalMakerLine::Position::Center)
        {
            if (!isLine)
            {
                lineCleared_ = true;
                counter_ = 0;
            }
        }
        else
        {
            counter_++;

            if (isLine)
            {
                waitingForLineRelease_ = true;
                state_ = State::FOLLOW_LINE;

                if (counter_ <= RECTANGLE_SMALL_GAP_MAX)
                {
                    state_ = State::RECTANGLE_FINISH;
                    counter_ = 0;
                    lineCleared_ = false;
                    waitingForLineRelease_ = false;
                }
                else if (counter_ >= TRIANGLE_MIN && counter_ <= TRIANGLE_MAX)
                {
                    lastDetected_ = Symbol::TRIANGLE;
                    return Symbol::TRIANGLE;
                }
                else if (counter_ > CIRCLE_THRESHOLD)
                {
                    lastDetected_ = Symbol::CIRCLE;
                    return Symbol::CIRCLE;
                }
                else
                {

                }
            }
        }
        break;

    case State::RECTANGLE_FINISH:
        robot.moveForward(scanSpeed_);
        clk::ms(countDelayMs_);

        mask = sensor.readMask();
        isLine = (mask & 0x1F) == 0x1F;

        if (!lineCleared_)
        {
            if (!isLine)
            {
                lineCleared_ = true;
                counter_ = 0;
            }
        }
        else
        {
            counter_++;

            if (isLine)
            {
                waitingForLineRelease_ = true;
                state_ = State::FOLLOW_LINE;

                if (counter_ > RECTANGLE_SMALL_GAP_MAX)
                {
                    lastDetected_ = Symbol::RECTANGLE;
                    return Symbol::RECTANGLE;
                }
                else
                {
                    char buffer[10];
                    utoa(counter_, buffer, 10);
                }
            }
        }
        break;
    }

    return Symbol::NONE;
}

void SymbolDetector::reset()
{
    state_ = State::FOLLOW_LINE;
    counter_ = 0;
    lineCleared_ = false;
    waitingForLineRelease_ = false;
    lastDetected_ = Symbol::NONE;
}
bool SymbolDetector::isScanning() const { return state_ != State::FOLLOW_LINE; }
State SymbolDetector::getState() const { return state_; }
Symbol SymbolDetector::getLastDetected() const { return lastDetected_; }
uint8_t SymbolDetector::getCounter() const { return counter_; }
void SymbolDetector::setScanSpeed(uint8_t speed) { scanSpeed_ = speed; }
void SymbolDetector::setCountDelay(uint8_t delayMs) { countDelayMs_ = delayMs; }
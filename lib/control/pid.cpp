#include "pid.hpp"
#include <avr/io.h>

using namespace pid;

int16_t Controller::step(int16_t setpoint, int16_t meas)
{
    int16_t e = setpoint - meas;
    int32_t newI = (int32_t)i + mul(Ki, e);
    if (newI > outMax)
        newI = outMax;
    if (newI < outMin)
        newI = outMin;
    i = (int16_t)newI;
    int16_t d = e - prev;
    prev = e;
    int16_t u = mul(Kp, e) + i + mul(Kd, d);
    if (u > outMax)
        u = outMax;
    if (u < outMin)
        u = outMin;
    return u;
}
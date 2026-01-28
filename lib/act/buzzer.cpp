#include "buzzer.hpp"
#include "core/gpio.hpp"
#include "core/clock.hpp"
#include "core/timer.hpp"
#include <avr/io.h>

void buzzer::init()
{
    gpio::make(gpio::Port::D, 5).modeOutput();
    gpio::make(gpio::Port::D, 4).modeOutput();

    
    timer::setup(timer::Id::T1, timer::Mode::CTC);

    TCCR1A |= (1 << COM1A0);
    TCCR1A &= ~(1 << COM1A1);

    buzzer::stop();
}

void buzzer::tone(uint16_t hz)
{
    if (hz < 20)
    {
        buzzer::stop();
        return;
    }
    TCCR1A |= (1 << COM1A0);

    uint16_t prescalers[] = {1, 8, 64, 256, 1024};

    for (uint8_t i = 0; i < 5; i++)
    {
        uint32_t p = prescalers[i];

        uint32_t top = (F_CPU / (2UL * p * hz)) - 1UL;

        if (top <= 65535)
        {
            timer::setCompareA(timer::Id::T1, (uint16_t)top);
            timer::setPrescaler(timer::Id::T1, (uint16_t)p);
            return;
        }
    }

    timer::setPrescaler(timer::Id::T1, 1024);
    timer::setCompareA(timer::Id::T1, 65535);
}

void buzzer::stop()
{
    timer::setPrescaler(timer::Id::T1, 0);
    TCCR1A &= ~(1 << COM1A0);
}

void buzzer::piezoSymbolRoutineWhenObstacle(ir_detector::InfraredDetector &sensor)
{
    while (true)
    {
        for (int i = 0; i < 3; i++)
        {
            tone(200);
            clk::ms(250);
            stop();
            clk::ms(50);
        }
        if (sensor.waitingForPathClear(2000))
        {
            break;
        }

    }

    uint16_t notes[] = {523, 659, 784, 1046, 784, 659, 523};
    for (uint16_t f : notes)
    {
        tone(f);
        clk::ms(300);
        stop();
        clk::ms(50);
    }
}
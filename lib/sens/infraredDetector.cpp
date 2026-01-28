#include "infraredDetector.hpp"

namespace ir_detector
{

    InfraredDetector::InfraredDetector()
        : adc_(),
          pin_(gpio::make(gpio::Port::A, 6))
    {
        pin_.modeInput();
    }

    void InfraredDetector::sample()
    {
        uint16_t raw = static_cast<uint16_t>(adc_.lecture(ADC_CHANNEL) & 0x03FF);
        lastRaw_ = raw;
        updatePoleStateFromRaw(raw);
    }

    uint16_t InfraredDetector::readRaw10()
    {
        sample();
        return lastRaw_;
    }

    uint8_t InfraredDetector::distanceCm()
    {
        sample();
        uint16_t raw = lastRaw_;
        if (raw < 5U)
        {
            lastDistance_ = MAX_CM;
            return lastDistance_;
        }

        float voltage =
            (static_cast<float>(raw) * VCC) / 1023.0f;

        if (voltage <= B + 0.02f)
        {
            lastDistance_ = MAX_CM;
            return lastDistance_;
        }

        float d = A / (voltage - B);

        if (d < static_cast<float>(MIN_CM))
        {
            d = static_cast<float>(MIN_CM);
        }
        else if (d > static_cast<float>(MAX_CM))
        {
            d = static_cast<float>(MAX_CM);
        }

        lastDistance_ = static_cast<uint8_t>(d + 0.5f);
        return lastDistance_;
    }

    bool InfraredDetector::detect(uint8_t threshold_cm)
    {
        uint8_t d1 = distanceCm();
        clk::ms(40);
        uint8_t d2 = distanceCm();

        return (d1 <= threshold_cm) && (d2 <= threshold_cm);
    }

    bool InfraredDetector::isAtTenInches() const
    {
        return (lastRaw_ >= RAW_10IN_MIN) &&
               (lastRaw_ <= RAW_10IN_MAX);
    }

    bool InfraredDetector::isAtFourInches() const
    {
        return (lastRaw_ >= RAW_4IN_MIN) &&
               (lastRaw_ <= RAW_4IN_MAX);
    }

    uint8_t InfraredDetector::progressTenToFourPct() const
    {
        if (lastRaw_ <= RAW_MIN_PROG)
        {
            return 0U;
        }

        if (lastRaw_ >= RAW_MAX_PROG)
        {
            return 100U;
        }

        uint16_t num = static_cast<uint16_t>(lastRaw_ - RAW_MIN_PROG);
        uint16_t denom = static_cast<uint16_t>(RAW_MAX_PROG - RAW_MIN_PROG);

        if (denom == 0U)
        {
            return 0U;
        }

        uint32_t val = (static_cast<uint32_t>(num) * 100U) / denom;
        if (val > 100U)
        {
            val = 100U;
        }
        return static_cast<uint8_t>(val);
    }

    bool InfraredDetector::polePresent() const
    {
        return polePresent_;
    }

    bool InfraredDetector::waitingForPathClear(uint16_t timeoutMs)
    {
        uint16_t elapsed = 0;
        const uint16_t stepMs = 100;

        while (elapsed < timeoutMs)
        {
            sample();

            if (pathClear())
            {
                return true;
            }

            clk::ms(stepMs);
            elapsed += stepMs;
        }

        return false;
    }

    void InfraredDetector::updatePoleStateFromRaw(uint16_t raw)
    {
        if (polePresent_)
        {
            if (raw <= RAW_POLE_CLEAR)
            {
                polePresent_ = false;
            }
        }
        else
        {
            if (raw >= RAW_POLE_PRESENT)
            {
                polePresent_ = true;
            }
        }
    }

}

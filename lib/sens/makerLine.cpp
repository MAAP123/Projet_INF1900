#include "makerLine.hpp"

using namespace line_sensor;

DigitalMakerLine::DigitalMakerLine(gpio::Pin d1,
                                   gpio::Pin d2,
                                   gpio::Pin d3,
                                   gpio::Pin d4,
                                   gpio::Pin d5)
    : d1_(d1), d2_(d2), d3_(d3), d4_(d4), d5_(d5)
{
    d1_.modeInput();
    d2_.modeInput();
    d3_.modeInput();
    d4_.modeInput();
    d5_.modeInput();
}

uint8_t DigitalMakerLine::readMask() const
{
    uint8_t m = 0;
    if (d1_.read()) m |= (1u << 0);
    if (d2_.read()) m |= (1u << 1);
    if (d3_.read()) m |= (1u << 2);
    if (d4_.read()) m |= (1u << 3);
    if (d5_.read()) m |= (1u << 4);
    return m;
}

DigitalMakerLine::Position DigitalMakerLine::position() const
{
    const uint8_t m = readMask();

    if (m == 0x00)
        return Position::NoLine;

    if ((m & 0x1F) == 0x1F)
        return Position::Cross;

    switch (m)
    {
    case 0b00001:
    case 0b00011:
        return Position::FarLeft;

    case 0b00010:
        return Position::Left;

    case 0b00100:
    case 0b00110:
    case 0b01100:
    case 0b01110:
        return Position::Center;

    case 0b01000:
        return Position::Right;

    case 0b10000:
    case 0b11000:
        return Position::FarRight;

    default:
        const int weights[5] = { -2, -1, 0, +1, +2 };

        int sum = 0;
        int count = 0;

        for (int i = 0; i < 5; ++i)
        {
            if (m & (1u << i))
            {
                sum += weights[i];
                ++count;
            }
        }

        if (count == 0)
            return Position::NoLine;

        float avg = static_cast<float>(sum) / static_cast<float>(count);

        if (avg <= -1.5f) return Position::FarLeft;
        if (avg <  -0.5f) return Position::Left;
        if (avg <=  0.5f) return Position::Center;
        if (avg <   1.5f) return Position::Right;
        return Position::FarRight;
    }
}

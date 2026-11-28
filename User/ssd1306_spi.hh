#pragma once

#include "hal/gpio.hh"

#include <cstddef>
#include <cstdint>

namespace display
{
    template <
        typename DcPin,
        typename ResetPin,
        typename DataPin,
        typename ClockPin>
        requires hal::gpio::GpioConcept<DcPin> &&
                 hal::gpio::GpioConcept<ResetPin> &&
                 hal::gpio::GpioConcept<DataPin> &&
                 hal::gpio::GpioConcept<ClockPin>
    class SSD1306Spi
    {
    public:
        static constexpr std::uint16_t Width    = 128;
        static constexpr std::uint16_t Height   = 64;
        static constexpr std::size_t BufferSize = Width * Height / 8;

        void init();
        void clear();
        void fill_rect(std::int16_t x, std::int16_t y, std::int16_t width, std::int16_t height, bool color);
        void draw_pixel(std::int16_t x, std::int16_t y, bool color = true);
        void draw_char(std::int16_t x, std::int16_t y, char c, bool color = true);
        void draw_string(std::int16_t x, std::int16_t y, const char *text, bool color = true);
        void display();

    private:
        std::uint8_t buffer_[BufferSize]{};

        void write_command(std::uint8_t command);
        void write_byte(std::uint8_t value);
    };
} // namespace display

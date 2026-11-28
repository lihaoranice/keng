#include "ssd1306_spi.hh"

#include "hal/timer.hh"
#include "util/font6x8.h"

#include <cstring>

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
    void SSD1306Spi<DcPin, ResetPin, DataPin, ClockPin>::init()
    {
        ClockPin::reset();
        DataPin::reset();
        DcPin::reset();

        ResetPin::reset();
        hal::time::delay(20);
        ResetPin::set();
        hal::time::delay(20);

        constexpr std::uint8_t commands[] = {
            0xAE,       // display off
            0xD5, 0x80, // clock divide
            0xA8, 0x3F, // multiplex ratio 64
            0xD3, 0x00, // display offset
            0x40,       // start line 0
            0x8D, 0x14, // charge pump on
            0x20, 0x00, // horizontal addressing
            0xA1,       // segment remap
            0xC8,       // COM scan direction
            0xDA, 0x12, // COM pins
            0x81, 0xCF, // contrast
            0xD9, 0xF1, // precharge
            0xDB, 0x40, // VCOMH
            0xA4,       // follow RAM
            0xA6,       // normal display
            0x2E,       // scroll off
            0xAF,       // display on
        };

        for (const std::uint8_t command : commands) {
            write_command(command);
        }

        clear();
        display();
    }

    template <
        typename DcPin,
        typename ResetPin,
        typename DataPin,
        typename ClockPin>
        requires hal::gpio::GpioConcept<DcPin> &&
                 hal::gpio::GpioConcept<ResetPin> &&
                 hal::gpio::GpioConcept<DataPin> &&
                 hal::gpio::GpioConcept<ClockPin>
    void SSD1306Spi<DcPin, ResetPin, DataPin, ClockPin>::clear()
    {
        std::memset(buffer_, 0, sizeof(buffer_));
    }

    template <
        typename DcPin,
        typename ResetPin,
        typename DataPin,
        typename ClockPin>
        requires hal::gpio::GpioConcept<DcPin> &&
                 hal::gpio::GpioConcept<ResetPin> &&
                 hal::gpio::GpioConcept<DataPin> &&
                 hal::gpio::GpioConcept<ClockPin>
    void SSD1306Spi<DcPin, ResetPin, DataPin, ClockPin>::fill_rect(
        std::int16_t x, std::int16_t y, std::int16_t width, std::int16_t height, bool color)
    {
        if (width <= 0 || height <= 0) return;

        for (std::int16_t row = 0; row < height; ++row) {
            for (std::int16_t column = 0; column < width; ++column) {
                draw_pixel(x + column, y + row, color);
            }
        }
    }

    template <
        typename DcPin,
        typename ResetPin,
        typename DataPin,
        typename ClockPin>
        requires hal::gpio::GpioConcept<DcPin> &&
                 hal::gpio::GpioConcept<ResetPin> &&
                 hal::gpio::GpioConcept<DataPin> &&
                 hal::gpio::GpioConcept<ClockPin>
    void SSD1306Spi<DcPin, ResetPin, DataPin, ClockPin>::draw_pixel(
        std::int16_t x, std::int16_t y, bool color)
    {
        if (x < 0 || x >= Width || y < 0 || y >= Height) return;

        const auto index = static_cast<std::size_t>(x) +
                           static_cast<std::size_t>(y / 8) * Width;
        const auto mask = static_cast<std::uint8_t>(1U << (y % 8));

        if (color) {
            buffer_[index] |= mask;
        } else {
            buffer_[index] &= static_cast<std::uint8_t>(~mask);
        }
    }

    template <
        typename DcPin,
        typename ResetPin,
        typename DataPin,
        typename ClockPin>
        requires hal::gpio::GpioConcept<DcPin> &&
                 hal::gpio::GpioConcept<ResetPin> &&
                 hal::gpio::GpioConcept<DataPin> &&
                 hal::gpio::GpioConcept<ClockPin>
    void SSD1306Spi<DcPin, ResetPin, DataPin, ClockPin>::draw_char(
        std::int16_t x, std::int16_t y, char c, bool color)
    {
        const auto character = static_cast<unsigned char>(c);
        if (character < 32 || character > 126) return;

        for (std::uint8_t column = 0; column < 6; ++column) {
            const std::uint8_t pixels = font6x8_ascii[character][column];
            for (std::uint8_t row = 0; row < 8; ++row) {
                if ((pixels & (1U << row)) != 0) {
                    draw_pixel(x + column, y + row, color);
                }
            }
        }
    }

    template <
        typename DcPin,
        typename ResetPin,
        typename DataPin,
        typename ClockPin>
        requires hal::gpio::GpioConcept<DcPin> &&
                 hal::gpio::GpioConcept<ResetPin> &&
                 hal::gpio::GpioConcept<DataPin> &&
                 hal::gpio::GpioConcept<ClockPin>
    void SSD1306Spi<DcPin, ResetPin, DataPin, ClockPin>::draw_string(
        std::int16_t x, std::int16_t y, const char *text, bool color)
    {
        while (*text != '\0' && x + 6 <= Width) {
            draw_char(x, y, *text, color);
            x += 6;
            ++text;
        }
    }

    template <
        typename DcPin,
        typename ResetPin,
        typename DataPin,
        typename ClockPin>
        requires hal::gpio::GpioConcept<DcPin> &&
                 hal::gpio::GpioConcept<ResetPin> &&
                 hal::gpio::GpioConcept<DataPin> &&
                 hal::gpio::GpioConcept<ClockPin>
    void SSD1306Spi<DcPin, ResetPin, DataPin, ClockPin>::display()
    {
        write_command(0x21);
        write_command(0);
        write_command(Width - 1);
        write_command(0x22);
        write_command(0);
        write_command(Height / 8 - 1);

        DcPin::set();
        for (const std::uint8_t value : buffer_) {
            write_byte(value);
        }
    }

    template <
        typename DcPin,
        typename ResetPin,
        typename DataPin,
        typename ClockPin>
        requires hal::gpio::GpioConcept<DcPin> &&
                 hal::gpio::GpioConcept<ResetPin> &&
                 hal::gpio::GpioConcept<DataPin> &&
                 hal::gpio::GpioConcept<ClockPin>
    void SSD1306Spi<DcPin, ResetPin, DataPin, ClockPin>::write_command(
        std::uint8_t command)
    {
        DcPin::reset();
        write_byte(command);
    }

    template <
        typename DcPin,
        typename ResetPin,
        typename DataPin,
        typename ClockPin>
        requires hal::gpio::GpioConcept<DcPin> &&
                 hal::gpio::GpioConcept<ResetPin> &&
                 hal::gpio::GpioConcept<DataPin> &&
                 hal::gpio::GpioConcept<ClockPin>
    void SSD1306Spi<DcPin, ResetPin, DataPin, ClockPin>::write_byte(
        std::uint8_t value)
    {
        for (std::uint8_t mask = 0x80; mask != 0; mask >>= 1) {
            if ((value & mask) != 0) {
                DataPin::set();
            } else {
                DataPin::reset();
            }

            ClockPin::set();
            ClockPin::reset();
        }
    }

    template class SSD1306Spi<
        hal::gpio::PD<11>,
        hal::gpio::PD<12>,
        hal::gpio::PD<13>,
        hal::gpio::PD<14>>;
} // namespace display

#pragma once

#include <cmath>
#include <cstdint>

namespace display
{
    namespace detail
    {
        inline std::uint16_t scaled_magnitude(
            float value,
            float maximum_value,
            float scale) noexcept
        {
            float magnitude = std::fabs(value);
            if (!std::isfinite(magnitude)) {
                magnitude = 0.0f;
            } else if (magnitude > maximum_value) {
                magnitude = maximum_value;
            }

            return static_cast<std::uint16_t>(magnitude * scale + 0.5f);
        }

        inline char sign_character(float value, std::uint16_t scaled) noexcept
        {
            return value < 0.0f && scaled != 0 ? '-' : ' ';
        }
    } // namespace detail

    inline void format_rpm(float value, char (&text)[7]) noexcept
    {
        constexpr float maximum_value = 99.994f;
        constexpr float scale = 100.0f;
        const std::uint16_t scaled =
            detail::scaled_magnitude(value, maximum_value, scale);

        text[0] = detail::sign_character(value, scaled);
        text[1] = static_cast<char>('0' + scaled / 1000U);
        text[2] = static_cast<char>('0' + (scaled / 100U) % 10U);
        text[3] = '.';
        text[4] = static_cast<char>('0' + (scaled / 10U) % 10U);
        text[5] = static_cast<char>('0' + scaled % 10U);
        text[6] = '\0';
    }

    inline void format_gyro(float value, char (&text)[7]) noexcept
    {
        constexpr float maximum_value = 999.94f;
        constexpr float scale = 10.0f;
        const std::uint16_t scaled =
            detail::scaled_magnitude(value, maximum_value, scale);
        const std::uint16_t whole = scaled / 10U;

        text[0] = detail::sign_character(value, scaled);
        text[1] = whole >= 100U
                      ? static_cast<char>('0' + whole / 100U)
                      : ' ';
        text[2] = whole >= 10U
                      ? static_cast<char>('0' + (whole / 10U) % 10U)
                      : ' ';
        text[3] = static_cast<char>('0' + whole % 10U);
        text[4] = '.';
        text[5] = static_cast<char>('0' + scaled % 10U);
        text[6] = '\0';
    }
} // namespace display

#pragma once

#include <array>
#include <cstdint>

namespace motor::quadrature
{
    constexpr std::array<std::int8_t, 16> TransitionTable = {
         0,  1, -1,  0,
        -1,  0,  0,  1,
         1,  0,  0, -1,
         0, -1,  1,  0,
    };

    constexpr std::int8_t transition(
        std::uint8_t previous_state,
        std::uint8_t current_state) noexcept
    {
        const auto index =
            static_cast<std::size_t>(((previous_state & 0x03U) << 2U) |
                                     (current_state & 0x03U));
        return TransitionTable[index];
    }

    static_assert(transition(0, 1) == 1);
    static_assert(transition(1, 3) == 1);
    static_assert(transition(3, 2) == 1);
    static_assert(transition(2, 0) == 1);

    static_assert(transition(0, 2) == -1);
    static_assert(transition(2, 3) == -1);
    static_assert(transition(3, 1) == -1);
    static_assert(transition(1, 0) == -1);

    static_assert(transition(0, 0) == 0);
    static_assert(transition(0, 3) == 0);
} // namespace motor::quadrature

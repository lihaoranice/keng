#pragma once

#include "hal/encoder.hh"

#include <cstdint>

namespace motor
{
    class SoftEncoderC
    {
    public:
        hal::Status init();
        hal::Status start();
        hal::Status stop();

        void update();
        std::int32_t position() const;
        std::int32_t delta() const;
        void set_position(std::int32_t position);
        hal::encoder::Direction direction() const;

        static void handle_exti(std::uint16_t pin) noexcept;

    private:
        static std::uint8_t read_state() noexcept;
        static std::int32_t read_count() noexcept;
        static void write_count(std::int32_t count) noexcept;

        static volatile std::int32_t hardware_count_;
        static volatile std::uint8_t previous_state_;
        static volatile bool started_;

        std::int32_t last_count_ = 0;
        std::int32_t position_ = 0;
        std::int32_t delta_ = 0;
        hal::encoder::Direction direction_ = hal::encoder::Direction::Stop;
    };
} // namespace motor

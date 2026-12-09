#pragma once

#include "icm20948.hh"

namespace imu
{
    class Icm20948HalTransport final : public Icm20948Transport
    {
    public:
        bool read_register(
            std::uint8_t reg,
            std::uint8_t *data,
            std::size_t size) override;
        bool write_register(std::uint8_t reg, std::uint8_t value) override;
        void delay_ms(std::uint32_t milliseconds) override;
    };
} // namespace imu

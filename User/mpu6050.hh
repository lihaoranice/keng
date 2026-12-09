#pragma once

#include "icm20948.hh"

namespace imu
{
    class Mpu6050
    {
    public:
        static constexpr std::uint8_t WhoAmIRegister = 0x75;
        static constexpr std::uint8_t ExpectedWhoAmI = 0x68;

        static constexpr std::uint8_t SampleRateDividerRegister = 0x19;
        static constexpr std::uint8_t ConfigurationRegister = 0x1A;
        static constexpr std::uint8_t GyroConfigRegister = 0x1B;
        static constexpr std::uint8_t AccelConfigRegister = 0x1C;
        static constexpr std::uint8_t InterruptPinConfigRegister = 0x37;
        static constexpr std::uint8_t InterruptEnableRegister = 0x38;
        static constexpr std::uint8_t SensorDataRegister = 0x3B;
        static constexpr std::uint8_t PowerManagement1Register = 0x6B;

        explicit Mpu6050(Icm20948Transport &transport)
            : transport_(transport)
        {
        }

        InitStatus init();
        UpdateStatus update();

        const Sample &sample() const
        {
            return sample_;
        }

        const RawSample &raw_sample() const
        {
            return raw_sample_;
        }

        std::uint8_t identity() const
        {
            return identity_;
        }

        bool initialized() const
        {
            return initialized_;
        }

    private:
        bool write_register(std::uint8_t reg, std::uint8_t value);
        void parse_sample(const std::uint8_t *data);

        Icm20948Transport &transport_;
        Sample sample_{};
        RawSample raw_sample_{};
        std::uint8_t identity_ = 0;
        bool initialized_ = false;
    };
} // namespace imu

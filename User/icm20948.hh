#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>

namespace imu
{
    enum class InitStatus : std::uint8_t {
        Ready,
        CommunicationError,
        UnexpectedDevice,
    };

    enum class UpdateStatus : std::uint8_t {
        Ready,
        CommunicationError,
        NotInitialized,
        NoData,
    };

    struct Vector3 {
        float x = 0.0f;
        float y = 0.0f;
        float z = 0.0f;
    };

    struct RawSample {
        std::int16_t accel_x = 0;
        std::int16_t accel_y = 0;
        std::int16_t accel_z = 0;
        std::int16_t gyro_x = 0;
        std::int16_t gyro_y = 0;
        std::int16_t gyro_z = 0;
        std::int16_t temperature = 0;
    };

    struct Sample {
        Vector3 accel_g{};
        Vector3 gyro_dps{};
        float temperature_c = 0.0f;
    };

    class Icm20948Transport
    {
    public:
        virtual ~Icm20948Transport() = default;

        virtual bool read_register(
            std::uint8_t reg,
            std::uint8_t *data,
            std::size_t size) = 0;
        virtual bool write_register(std::uint8_t reg, std::uint8_t value) = 0;
        virtual void delay_ms(std::uint32_t milliseconds) = 0;
    };

    class Icm20948
    {
    public:
        static constexpr std::uint8_t WhoAmIRegister = 0x00;
        static constexpr std::uint8_t ExpectedWhoAmI = 0xEA;

        static constexpr std::uint8_t PowerManagement1Register = 0x06;
        static constexpr std::uint8_t PowerManagement2Register = 0x07;
        static constexpr std::uint8_t InterruptPinConfigRegister = 0x0F;
        static constexpr std::uint8_t InterruptEnable1Register = 0x11;
        static constexpr std::uint8_t GyroConfig1Register = 0x1A;
        static constexpr std::uint8_t AccelConfigRegister = 0x14;
        static constexpr std::uint8_t SensorDataRegister = 0x2D;
        static constexpr std::uint8_t RegisterBankSelectRegister = 0x7F;

        explicit Icm20948(Icm20948Transport &transport)
            : transport_(transport)
        {
        }

        InitStatus init();
        UpdateStatus update();
        void notify_data_ready() noexcept;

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
        bool select_bank_zero();
        bool write_register(std::uint8_t reg, std::uint8_t value);
        void parse_sample(const std::uint8_t *data);

        Icm20948Transport &transport_;
        Sample sample_{};
        RawSample raw_sample_{};
        std::atomic<bool> data_ready_{false};
        std::uint8_t identity_ = 0;
        bool initialized_ = false;
    };
} // namespace imu

#include "mpu6050.hh"

#include <array>

namespace imu
{
    namespace
    {
        constexpr std::uint8_t ResetBit = 0x80;
        constexpr std::uint8_t AutoClockSelect = 0x01;
        constexpr std::uint8_t DataReadyInterrupt = 0x01;
        constexpr std::uint8_t SampleDataSize = 14;
        constexpr std::uint8_t SampleRateDivider = 0x04;
        constexpr std::uint8_t DigitalLowPassConfig = 0x03;
        constexpr std::uint32_t ResetDelayMs = 100;

        constexpr float AccelLsbPerG = 16384.0f;
        constexpr float GyroLsbPerDps = 131.0f;
        constexpr float TemperatureLsbPerCelsius = 340.0f;
        constexpr float TemperatureOffsetCelsius = 36.53f;

        std::int16_t decode_be16(std::uint8_t high, std::uint8_t low)
        {
            const auto raw =
                static_cast<std::uint16_t>(
                    static_cast<std::uint16_t>(high) << 8U) |
                static_cast<std::uint16_t>(low);
            return static_cast<std::int16_t>(raw);
        }
    }

    InitStatus Mpu6050::init()
    {
        initialized_ = false;

        if (!transport_.read_register(WhoAmIRegister, &identity_, 1)) {
            return InitStatus::CommunicationError;
        }
        if (identity_ != ExpectedWhoAmI) {
            return InitStatus::UnexpectedDevice;
        }

        if (!write_register(PowerManagement1Register, ResetBit)) {
            return InitStatus::CommunicationError;
        }
        transport_.delay_ms(ResetDelayMs);

        if (!write_register(PowerManagement1Register, AutoClockSelect) ||
            !write_register(SampleRateDividerRegister, SampleRateDivider) ||
            !write_register(ConfigurationRegister, DigitalLowPassConfig) ||
            !write_register(GyroConfigRegister, 0x00) ||
            !write_register(AccelConfigRegister, 0x00) ||
            !write_register(InterruptPinConfigRegister, 0x00) ||
            !write_register(InterruptEnableRegister, DataReadyInterrupt)) {
            return InitStatus::CommunicationError;
        }

        initialized_ = true;
        return InitStatus::Ready;
    }

    UpdateStatus Mpu6050::update()
    {
        if (!initialized_) {
            return UpdateStatus::NotInitialized;
        }

        std::array<std::uint8_t, SampleDataSize> data{};
        if (!transport_.read_register(
                SensorDataRegister,
                data.data(),
                data.size())) {
            return UpdateStatus::CommunicationError;
        }

        parse_sample(data.data());
        return UpdateStatus::Ready;
    }

    bool Mpu6050::write_register(std::uint8_t reg, std::uint8_t value)
    {
        return transport_.write_register(reg, value);
    }

    void Mpu6050::parse_sample(const std::uint8_t *data)
    {
        raw_sample_.accel_x = decode_be16(data[0], data[1]);
        raw_sample_.accel_y = decode_be16(data[2], data[3]);
        raw_sample_.accel_z = decode_be16(data[4], data[5]);
        raw_sample_.temperature = decode_be16(data[6], data[7]);
        raw_sample_.gyro_x = decode_be16(data[8], data[9]);
        raw_sample_.gyro_y = decode_be16(data[10], data[11]);
        raw_sample_.gyro_z = decode_be16(data[12], data[13]);

        sample_.accel_g.x =
            static_cast<float>(raw_sample_.accel_x) / AccelLsbPerG;
        sample_.accel_g.y =
            static_cast<float>(raw_sample_.accel_y) / AccelLsbPerG;
        sample_.accel_g.z =
            static_cast<float>(raw_sample_.accel_z) / AccelLsbPerG;
        sample_.gyro_dps.x =
            static_cast<float>(raw_sample_.gyro_x) / GyroLsbPerDps;
        sample_.gyro_dps.y =
            static_cast<float>(raw_sample_.gyro_y) / GyroLsbPerDps;
        sample_.gyro_dps.z =
            static_cast<float>(raw_sample_.gyro_z) / GyroLsbPerDps;
        sample_.temperature_c =
            static_cast<float>(raw_sample_.temperature) /
                TemperatureLsbPerCelsius +
            TemperatureOffsetCelsius;
    }
} // namespace imu

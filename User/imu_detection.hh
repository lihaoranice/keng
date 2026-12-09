#pragma once

#include "mpu6050.hh"

namespace imu
{
    enum class DeviceType : std::uint8_t {
        unknown,
        mpu6050,
        icm20948,
    };

    struct DeviceDetection {
        DeviceType device = DeviceType::unknown;
        bool communicated = false;
    };

    inline DeviceDetection detect_device(Icm20948Transport &transport)
    {
        std::uint8_t identity = 0;
        if (!transport.read_register(
                Icm20948::WhoAmIRegister,
                &identity,
                1)) {
            return {};
        }

        if (identity == Icm20948::ExpectedWhoAmI) {
            return {DeviceType::icm20948, true};
        }

        if (!transport.read_register(
                Mpu6050::WhoAmIRegister,
                &identity,
                1)) {
            return {};
        }

        if (identity == Mpu6050::ExpectedWhoAmI) {
            return {DeviceType::mpu6050, true};
        }

        return {DeviceType::unknown, true};
    }
} // namespace imu

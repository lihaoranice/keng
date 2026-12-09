#include "icm20948_hal_transport.hh"

#include "i2c.h"

namespace imu
{
    namespace
    {
        constexpr std::uint16_t DeviceAddress = 0x68U << 1U;
        constexpr std::uint32_t TransferTimeoutMs = 5;
    }

    bool Icm20948HalTransport::read_register(
        std::uint8_t reg,
        std::uint8_t *data,
        std::size_t size)
    {
        if (data == nullptr || size == 0 || size > UINT16_MAX) return false;

        return HAL_I2C_Mem_Read(
                   &hi2c2,
                   DeviceAddress,
                   reg,
                   I2C_MEMADD_SIZE_8BIT,
                   data,
                   static_cast<std::uint16_t>(size),
                   TransferTimeoutMs) == HAL_OK;
    }

    bool Icm20948HalTransport::write_register(
        std::uint8_t reg,
        std::uint8_t value)
    {
        return HAL_I2C_Mem_Write(
                   &hi2c2,
                   DeviceAddress,
                   reg,
                   I2C_MEMADD_SIZE_8BIT,
                   &value,
                   1,
                   TransferTimeoutMs) == HAL_OK;
    }

    void Icm20948HalTransport::delay_ms(std::uint32_t milliseconds)
    {
        HAL_Delay(milliseconds);
    }
} // namespace imu

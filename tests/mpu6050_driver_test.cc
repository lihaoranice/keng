#include "mpu6050.hh"
#include "imu_detection.hh"

#include <array>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>

namespace
{
    class FakeTransport final : public imu::Icm20948Transport
    {
    public:
        FakeTransport()
        {
            registers_[imu::Mpu6050::WhoAmIRegister] =
                imu::Mpu6050::ExpectedWhoAmI;
        }

        bool read_register(
            std::uint8_t reg,
            std::uint8_t *data,
            std::size_t size) override
        {
            if (fail_reads || data == nullptr ||
                reg + size > registers_.size()) {
                return false;
            }

            for (std::size_t i = 0; i < size; ++i) {
                data[i] = registers_[reg + i];
            }
            return true;
        }

        bool write_register(std::uint8_t reg, std::uint8_t value) override
        {
            if (fail_writes || reg >= registers_.size()) return false;
            registers_[reg] = value;
            return true;
        }

        void delay_ms(std::uint32_t milliseconds) override
        {
            total_delay_ms += milliseconds;
        }

        void set_register(std::uint8_t reg, std::uint8_t value)
        {
            registers_[reg] = value;
        }

        std::uint8_t get_register(std::uint8_t reg) const
        {
            return registers_[reg];
        }

        bool fail_reads = false;
        bool fail_writes = false;
        std::uint32_t total_delay_ms = 0;

    private:
        std::array<std::uint8_t, 128> registers_{};
    };

    void test_rejects_unexpected_device()
    {
        FakeTransport transport;
        transport.set_register(imu::Mpu6050::WhoAmIRegister, 0x70);
        imu::Mpu6050 driver(transport);

        assert(driver.init() == imu::InitStatus::UnexpectedDevice);
        assert(!driver.initialized());
    }

    void test_initializes_mpu6050()
    {
        FakeTransport transport;
        imu::Mpu6050 driver(transport);

        assert(driver.init() == imu::InitStatus::Ready);
        assert(transport.get_register(imu::Mpu6050::PowerManagement1Register) == 0x01);
        assert(transport.get_register(imu::Mpu6050::SampleRateDividerRegister) == 0x04);
        assert(transport.get_register(imu::Mpu6050::ConfigurationRegister) == 0x03);
        assert(transport.get_register(imu::Mpu6050::GyroConfigRegister) == 0x00);
        assert(transport.get_register(imu::Mpu6050::AccelConfigRegister) == 0x00);
        assert(transport.get_register(imu::Mpu6050::InterruptEnableRegister) == 0x01);
        assert(transport.total_delay_ms >= 100);
    }

    void test_parses_and_scales_sensor_data()
    {
        FakeTransport transport;
        imu::Mpu6050 driver(transport);
        assert(driver.init() == imu::InitStatus::Ready);

        constexpr std::uint8_t sample[] = {
            0x40, 0x00, 0xC0, 0x00, 0x00, 0x00,
            0x12, 0x34,
            0xFF, 0x7D, 0x00, 0x83, 0x00, 0x00,
        };
        for (std::size_t i = 0; i < sizeof(sample); ++i) {
            transport.set_register(
                static_cast<std::uint8_t>(
                    imu::Mpu6050::SensorDataRegister + i),
                sample[i]);
        }

        assert(driver.update() == imu::UpdateStatus::Ready);
        const imu::Sample data = driver.sample();

        assert(std::fabs(data.accel_g.x - 1.0f) < 0.0001f);
        assert(std::fabs(data.accel_g.y + 1.0f) < 0.0001f);
        assert(std::fabs(data.accel_g.z) < 0.0001f);
        assert(std::fabs(data.gyro_dps.x + 1.0f) < 0.0001f);
        assert(std::fabs(data.gyro_dps.y - 1.0f) < 0.0001f);
        assert(std::fabs(data.gyro_dps.z) < 0.0001f);
        assert(std::fabs(data.temperature_c - 50.234f) < 0.01f);
    }

    void test_reports_communication_failure()
    {
        FakeTransport transport;
        transport.fail_reads = true;
        imu::Mpu6050 driver(transport);

        assert(driver.init() == imu::InitStatus::CommunicationError);
        assert(!driver.initialized());
    }

    void test_detects_supported_devices()
    {
        FakeTransport mpu_transport;
        assert(
            imu::detect_device(mpu_transport).device ==
            imu::DeviceType::mpu6050);

        FakeTransport icm_transport;
        icm_transport.set_register(0x00, 0xEA);
        assert(
            imu::detect_device(icm_transport).device ==
            imu::DeviceType::icm20948);
    }

    void test_reports_unknown_device()
    {
        FakeTransport transport;
        transport.set_register(0x00, 0x12);
        transport.set_register(0x75, 0x71);

        assert(
            imu::detect_device(transport).device ==
            imu::DeviceType::unknown);
    }
}

int main()
{
    test_rejects_unexpected_device();
    test_initializes_mpu6050();
    test_parses_and_scales_sensor_data();
    test_reports_communication_failure();
    test_detects_supported_devices();
    test_reports_unknown_device();
    std::puts("mpu6050 tests passed");
    return 0;
}

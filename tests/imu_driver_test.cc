#include "icm20948.hh"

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
            registers_[imu::Icm20948::WhoAmIRegister] =
                imu::Icm20948::ExpectedWhoAmI;
        }

        bool read_register(
            std::uint8_t reg,
            std::uint8_t *data,
            std::size_t size) override
        {
            if (fail_reads) return false;
            if (data == nullptr || reg + size > registers_.size()) return false;

            for (std::size_t i = 0; i < size; ++i) {
                data[i] = registers_[reg + i];
            }
            return true;
        }

        bool write_register(std::uint8_t reg, std::uint8_t value) override
        {
            if (fail_writes) return false;
            if (reg >= registers_.size()) return false;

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
        transport.set_register(imu::Icm20948::WhoAmIRegister, 0x12);
        imu::Icm20948 driver(transport);

        assert(driver.init() == imu::InitStatus::UnexpectedDevice);
        assert(!driver.initialized());
        assert(driver.identity() == 0x12);
    }

    void test_initializes_icm20948()
    {
        FakeTransport transport;
        imu::Icm20948 driver(transport);

        assert(driver.init() == imu::InitStatus::Ready);
        assert(driver.initialized());
        assert(transport.get_register(imu::Icm20948::PowerManagement1Register) == 0x01);
        assert(transport.get_register(imu::Icm20948::PowerManagement2Register) == 0x00);
        assert(transport.get_register(imu::Icm20948::GyroConfig1Register) == 0x00);
        assert(transport.get_register(imu::Icm20948::AccelConfigRegister) == 0x00);
        assert(transport.get_register(imu::Icm20948::InterruptEnable1Register) == 0x01);
        assert(transport.total_delay_ms >= 50);
    }

    void test_rejects_non_icm20948_identity()
    {
        FakeTransport transport;
        transport.set_register(imu::Icm20948::WhoAmIRegister, 0x87);
        imu::Icm20948 driver(transport);

        assert(driver.init() == imu::InitStatus::UnexpectedDevice);
        assert(driver.identity() == 0x87);
    }

    void test_reports_communication_failure()
    {
        FakeTransport transport;
        transport.fail_writes = true;
        imu::Icm20948 driver(transport);

        assert(driver.init() == imu::InitStatus::CommunicationError);
        assert(!driver.initialized());
    }

    void test_parses_and_scales_sensor_data()
    {
        FakeTransport transport;
        imu::Icm20948 driver(transport);
        assert(driver.init() == imu::InitStatus::Ready);

        constexpr std::uint8_t sample[] = {
            0x40, 0x00, 0xC0, 0x00, 0x00, 0x00,
            0xFF, 0x7D, 0x00, 0x83, 0x00, 0x00,
            0x12, 0x34,
        };
        for (std::size_t i = 0; i < sizeof(sample); ++i) {
            transport.set_register(
                static_cast<std::uint8_t>(imu::Icm20948::SensorDataRegister + i),
                sample[i]);
        }

        assert(driver.update() == imu::UpdateStatus::Ready);
        const imu::Sample sample_data = driver.sample();

        assert(std::fabs(sample_data.accel_g.x - 1.0f) < 0.0001f);
        assert(std::fabs(sample_data.accel_g.y + 1.0f) < 0.0001f);
        assert(std::fabs(sample_data.accel_g.z) < 0.0001f);
        assert(std::fabs(sample_data.gyro_dps.x + 1.0f) < 0.0001f);
        assert(std::fabs(sample_data.gyro_dps.y - 1.0f) < 0.0001f);
        assert(std::fabs(sample_data.gyro_dps.z) < 0.0001f);
        assert(std::fabs(sample_data.temperature_c - 34.958f) < 0.01f);
    }

    void test_update_fails_without_communication()
    {
        FakeTransport transport;
        imu::Icm20948 driver(transport);
        assert(driver.init() == imu::InitStatus::Ready);

        transport.fail_reads = true;
        assert(driver.update() == imu::UpdateStatus::CommunicationError);
    }

    void test_polling_update_does_not_require_interrupt_signal()
    {
        FakeTransport transport;
        imu::Icm20948 driver(transport);
        assert(driver.init() == imu::InitStatus::Ready);

        transport.set_register(
            imu::Icm20948::SensorDataRegister + 6,
            0x00);
        transport.set_register(
            imu::Icm20948::SensorDataRegister + 7,
            0x83);
        assert(driver.update() == imu::UpdateStatus::Ready);
        assert(std::fabs(driver.sample().gyro_dps.x - 1.0f) < 0.0001f);
    }
}

int main()
{
    test_rejects_unexpected_device();
    test_initializes_icm20948();
    test_rejects_non_icm20948_identity();
    test_reports_communication_failure();
    test_parses_and_scales_sensor_data();
    test_update_fails_without_communication();
    test_polling_update_does_not_require_interrupt_signal();
    std::puts("icm20948 tests passed");
    return 0;
}

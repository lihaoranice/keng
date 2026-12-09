#include "soft_encoder_c.hh"

#include "application.hh"
#include "main.h"
#include "quadrature_decoder.hh"

namespace motor
{
    volatile std::int32_t SoftEncoderC::hardware_count_ = 0;
    volatile std::uint8_t SoftEncoderC::previous_state_ = 0;
    volatile bool SoftEncoderC::started_ = false;

    hal::Status SoftEncoderC::init()
    {
        const std::uint32_t primask = __get_PRIMASK();
        __disable_irq();
        started_ = false;
        hardware_count_ = 0;
        previous_state_ = read_state();
        __set_PRIMASK(primask);

        last_count_ = 0;
        position_ = 0;
        delta_ = 0;
        direction_ = hal::encoder::Direction::Stop;
        return hal::Status::Ready;
    }

    hal::Status SoftEncoderC::start()
    {
        const std::uint32_t primask = __get_PRIMASK();
        __disable_irq();
        previous_state_ = read_state();
        last_count_ = hardware_count_;
        started_ = true;
        __set_PRIMASK(primask);
        return hal::Status::Ready;
    }

    hal::Status SoftEncoderC::stop()
    {
        const std::uint32_t primask = __get_PRIMASK();
        __disable_irq();
        started_ = false;
        __set_PRIMASK(primask);
        return hal::Status::Ready;
    }

    void SoftEncoderC::update()
    {
        const std::int32_t current = read_count();
        delta_ = current - last_count_;
        position_ = current;
        last_count_ = current;

        if (delta_ > 0) {
            direction_ = hal::encoder::Direction::Up;
        } else if (delta_ < 0) {
            direction_ = hal::encoder::Direction::Down;
        } else {
            direction_ = hal::encoder::Direction::Stop;
        }
    }

    std::int32_t SoftEncoderC::position() const
    {
        return position_;
    }

    std::int32_t SoftEncoderC::delta() const
    {
        return delta_;
    }

    void SoftEncoderC::set_position(std::int32_t position)
    {
        write_count(position);
        last_count_ = position;
        position_ = position;
        delta_ = 0;
        direction_ = hal::encoder::Direction::Stop;
    }

    hal::encoder::Direction SoftEncoderC::direction() const
    {
        return direction_;
    }

    void SoftEncoderC::handle_exti(std::uint16_t pin) noexcept
    {
        if (pin != ENC_C_A_Pin && pin != ENC_C_B_Pin) return;

        const std::uint8_t current = read_state();
        if (!started_) {
            previous_state_ = current;
            return;
        }

        const auto step = quadrature::transition(previous_state_, current);
        previous_state_ = current;
        hardware_count_ += step;
    }

    std::uint8_t SoftEncoderC::read_state() noexcept
    {
        const std::uint8_t a =
            HAL_GPIO_ReadPin(ENC_C_A_GPIO_Port, ENC_C_A_Pin) == GPIO_PIN_SET;
        const std::uint8_t b =
            HAL_GPIO_ReadPin(ENC_C_B_GPIO_Port, ENC_C_B_Pin) == GPIO_PIN_SET;
        return static_cast<std::uint8_t>((a << 1U) | b);
    }

    std::int32_t SoftEncoderC::read_count() noexcept
    {
        const std::uint32_t primask = __get_PRIMASK();
        __disable_irq();
        const std::int32_t count = hardware_count_;
        __set_PRIMASK(primask);
        return count;
    }

    void SoftEncoderC::write_count(std::int32_t count) noexcept
    {
        const std::uint32_t primask = __get_PRIMASK();
        __disable_irq();
        hardware_count_ = count;
        __set_PRIMASK(primask);
    }
} // namespace motor

extern "C" void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    if (GPIO_Pin == IMU_INT1_Pin) {
        application::imu_interrupt();
        return;
    }

    motor::SoftEncoderC::handle_exti(GPIO_Pin);
}

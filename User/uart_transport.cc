#include "uart_transport.hh"

#include "usart.h"

#include <array>
#include <cstring>

namespace uart_transport
{
    namespace
    {
        constexpr std::size_t RxCapacity = 256;
        constexpr std::size_t TxCapacity = 192;

        std::array<std::uint8_t, RxCapacity> rx_buffer{};
        std::array<char, TxCapacity> tx_buffer{};
        volatile std::size_t rx_head = 0;
        volatile std::size_t rx_tail = 0;
        volatile std::uint32_t rx_dropped = 0;
        volatile bool tx_busy = false;
        std::uint8_t rx_byte = 0;

        void rearm_rx()
        {
            (void)HAL_UART_Receive_IT(&huart3, &rx_byte, 1);
        }
    } // namespace

    void init() noexcept
    {
        rx_head = 0;
        rx_tail = 0;
        rx_dropped = 0;
        tx_busy = false;
        rearm_rx();
    }

    bool read(std::uint8_t &byte) noexcept
    {
        if (rx_tail == rx_head) return false;

        byte = rx_buffer[rx_tail];
        rx_tail = (rx_tail + 1) % RxCapacity;
        return true;
    }

    bool transmit(const char *data, std::size_t size) noexcept
    {
        if (tx_busy || data == nullptr || size == 0 || size > TxCapacity) {
            return false;
        }

        std::memcpy(tx_buffer.data(), data, size);
        tx_busy = true;
        if (HAL_UART_Transmit_IT(
                &huart3,
                reinterpret_cast<std::uint8_t *>(tx_buffer.data()),
                static_cast<std::uint16_t>(size)) != HAL_OK) {
            tx_busy = false;
            return false;
        }
        return true;
    }

    void on_rx_byte(std::uint8_t byte) noexcept
    {
        const std::size_t next = (rx_head + 1) % RxCapacity;
        if (next == rx_tail) {
            rx_dropped = rx_dropped + 1U;
            return;
        }

        rx_buffer[rx_head] = byte;
        rx_head = next;
    }

    void on_rx_complete() noexcept
    {
        on_rx_byte(rx_byte);
        rearm_rx();
    }

    void restart_rx() noexcept
    {
        rearm_rx();
    }

    void on_tx_complete() noexcept
    {
        tx_busy = false;
    }

    std::uint32_t dropped_rx_bytes() noexcept
    {
        return rx_dropped;
    }
} // namespace uart_transport

extern "C" void HAL_UART_RxCpltCallback(UART_HandleTypeDef *uart)
{
    if (uart->Instance == USART3) {
        uart_transport::on_rx_complete();
    }
}

extern "C" void HAL_UART_TxCpltCallback(UART_HandleTypeDef *uart)
{
    if (uart->Instance == USART3) {
        uart_transport::on_tx_complete();
    }
}

extern "C" void HAL_UART_ErrorCallback(UART_HandleTypeDef *uart)
{
    if (uart->Instance == USART3) {
        if (uart->RxState == HAL_UART_STATE_READY) {
            uart_transport::restart_rx();
        }
    }
}

#pragma once

#include <cstddef>
#include <cstdint>

namespace uart_transport
{
    void init() noexcept;
    bool read(std::uint8_t &byte) noexcept;
    bool transmit(const char *data, std::size_t size) noexcept;
    void on_rx_byte(std::uint8_t byte) noexcept;
    void on_rx_complete() noexcept;
    void restart_rx() noexcept;
    void on_tx_complete() noexcept;
    std::uint32_t dropped_rx_bytes() noexcept;
} // namespace uart_transport

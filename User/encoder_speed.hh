#pragma once

#include <cmath>

namespace control
{
    inline float rpm_from_encoder_delta(
        float delta_counts,
        float elapsed_ms,
        float counts_per_output_revolution) noexcept
    {
        if (!std::isfinite(delta_counts) ||
            !std::isfinite(elapsed_ms) ||
            !std::isfinite(counts_per_output_revolution) ||
            elapsed_ms <= 0.0f ||
            counts_per_output_revolution <= 0.0f) {
            return 0.0f;
        }

        return delta_counts * 1000.0f / elapsed_ms * 60.0f /
               counts_per_output_revolution;
    }
} // namespace control

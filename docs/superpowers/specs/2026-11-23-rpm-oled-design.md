# Output Shaft RPM And OLED Display Design

## Goal

Use output-shaft RPM as the only speed unit in the Motor A control stack and
show measured and target RPM on the SSD1306 display.

## Conversion

The encoder provides `3960` counts per output-shaft revolution after
quadrature decoding. This value already includes the 1:90 gear reduction.

```text
output_rpm = encoder_counts_per_second * 60 / 3960
           = encoder_counts_per_second / 66
```

The conversion is performed inside `MotorASpeedController`. The application
does not handle counts.

## Controller Interface

Rename the speed-facing API to:

```cpp
void set_target_rpm(float rpm);
float speed_rpm() const;
float target_rpm() const;
```

The PID receives RPM error and target values. The old efficient controller
response is preserved by scaling the previous counts-based gains:

```text
Kp = 0.002 * 66 = 0.132
Ki = 0.002 * 66 = 0.132
Kd = 0
```

The output limit remains +/-0.5 throttle and the default target remains 0 RPM.

## OLED Layout

The display uses the existing 128x64 SSD1306 driver:

```text
MOTOR A RPM
RPM  XX.XX
TGT  XX.XX
ENC READY
```

The two numeric lines preserve a fixed width and are fully cleared before each
redraw. Positive values reserve a leading space for alignment; negative values
use a minus sign.

The display refreshes every 200 ms. PID sampling remains every 10 ms.

## Verification

- Build and flash successfully.
- Confirm the controller no longer exposes counts/s as its primary speed unit.
- Use J-Link to set a nonzero RPM target and confirm measured RPM approaches it.
- Confirm both RPM and target lines update without stale characters.
- Reset the target to 0 RPM after testing.

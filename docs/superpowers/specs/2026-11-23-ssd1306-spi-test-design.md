# SSD1306 Software SPI Test Design

## Goal

Provide a working OLED test for the board's 128x64 SSD1306 display using the
PD11-PD14 four-wire software SPI interface and the in-project lull library.

## Hardware Mapping

The confirmed mapping from `bigkeng.ioc` and section 5 of `引脚定义.md` is:

| Signal | MCU pin | Direction |
|---|---|---|
| DC | PD11 | MCU output |
| RES | PD12 | MCU output |
| SDA/D1 | PD13 | MCU output |
| SCL/D0 | PD14 | MCU output |

The display has no MCU-controlled chip-select connection in the documented
harness. The driver therefore assumes the module's CS pin is permanently
selected.

## Architecture

Add a user-layer driver in `User/ssd1306_spi.hh` and
`User/ssd1306_spi.cc`.

The driver is a C++20 class template parameterized by lull GPIO types for DC,
RES, SDA, and SCL. The fixed board instantiation binds:

- `hal::gpio::PD<11>` to DC
- `hal::gpio::PD<12>` to RES
- `hal::gpio::PD<13>` to SDA
- `hal::gpio::PD<14>` to SCL

It owns a 128x64 pixel, 1024-byte framebuffer. Public operations are:

- `init()`: reset and initialize the panel.
- `clear()`: clear the framebuffer.
- `draw_pixel()`: set or clear one framebuffer pixel.
- `draw_string()`: render ASCII text using lull's `font6x8_ascii`.
- `display()`: transmit the framebuffer to the panel.

## SPI Protocol

Software SPI uses mode 0:

1. Place the MSB on SDA while SCL is low.
2. Drive SCL high.
3. Drive SCL low.
4. Repeat for all eight bits.

DC is low for commands and high for display data. RES is driven low briefly on
initialization, then high. No additional delay is inserted between bits because
the STM32F407 at 16 MHz cannot exceed the SSD1306 interface limit when using
the lull GPIO wrappers.

## Test Behavior

`application::init()` constructs and initializes the fixed board display
instance, clears it, renders the static lines `BIGKENG OLED` and
`SPI TEST OK`, and sends the first frame.

`application::loop()` waits 1000 ms between updates, increments a decimal
counter, redraws the dynamic region, and toggles a small status marker. This
proves that the main loop and repeated framebuffer uploads are working.

## Error Handling

The lull GPIO API used by the driver is non-failing and returns no status.
Initialization therefore has no recoverable error path. If the panel remains
blank, the remaining checks are hardware power, the documented pin mapping,
module CS selection, and display orientation.

## Build Integration

- Add `User/ssd1306_spi.cc` to the `bigkeng` CMake target.
- Keep the existing C++20 and lull linkage.
- Update `User/application.cc` to instantiate and exercise the display.

## Verification

- Configure and build the Release preset without warnings or errors.
- Confirm the new source is compiled with `-std=c++20`.
- Confirm `ssd1306_spi.cc.obj` is linked into `bigkeng.elf`.
- Inspect generated firmware size for plausible flash and RAM growth.
- Physical display verification requires flashing and is not part of this
  implementation step.

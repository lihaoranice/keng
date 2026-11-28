# User Application Entry Design

## Goal

Add a C++20 application layer under `User/` and connect it to the existing
STM32CubeMX-generated C entry point while making the in-project `lull` library
available to application code.

## Interface

`User/application.hh` provides the primary C++ interface:

```cpp
namespace application
{
    void init();
    void loop();
} // namespace application
```

Because `Core/Src/main.c` is compiled as C, the header also exposes two thin
C-linkage bridge functions:

```c
void application_init(void);
void application_loop(void);
```

The bridge functions forward directly to `application::init()` and
`application::loop()`. The implementation bodies remain empty for now so they
can serve as stable application extension points.

## Startup Flow

The existing `main()` remains responsible for hardware bootstrap:

1. `HAL_Init()`
2. `SystemClock_Config()`
3. `MX_GPIO_Init()`
4. `application_init()`
5. Call `application_loop()` repeatedly from the existing infinite loop.

All edits to `main.c` stay inside the existing `USER CODE` sections so future
STM32CubeMX regeneration preserves them.

## Build Integration

- Enable C++20 in the top-level CMake project.
- Add `lull-main` with `add_subdirectory()`.
- Compile `User/application.cc`.
- Add `User/` to the application include directories.
- Link the `lull` interface target to `bigkeng`.

## Error Handling

This change introduces no recovery paths. Startup errors continue to use the
existing `Error_Handler()`. The empty application entry points cannot fail.

## Verification

- Configure the `Release` CMake preset successfully.
- Build `bigkeng` successfully with the installed ARM GCC toolchain.
- Confirm the linker resolves `application_init()` and `application_loop()`.
- Use a compile-time lull type in `application.cc` to verify that the library
  headers and C++20 language setting are active.

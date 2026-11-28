# User Application Entry Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [x]`) syntax for tracking.

**Goal:** Add a C++20 `User/application` entry layer, expose it to the existing C `main()`, and link the in-project `lull` library.

**Architecture:** Keep STM32CubeMX hardware initialization in `Core/Src/main.c`. Put application logic behind `application::init()` and `application::loop()`, with C-linkage bridge functions for the C startup file. Integrate both `User/` and `lull-main` through the top-level CMake target.

**Tech Stack:** CMake 3.22+, C++20, ARM GNU Toolchain, STM32F407 HAL, lull

---

### Task 1: Add the application interface and bridge implementation

**Files:**
- Create: `User/application.hh`
- Create: `User/application.cc`

- [x] **Step 1: Create the public interface**

Create `User/application.hh` with this complete content:

```cpp
#pragma once

#ifdef __cplusplus
namespace application
{
    void init();
    void loop();
} // namespace application

extern "C"
{
#endif

void application_init(void);
void application_loop(void);

#ifdef __cplusplus
} // extern "C"
#endif
```

- [x] **Step 2: Create the implementation**

Create `User/application.cc` with this complete content:

```cpp
#include "application.hh"

#include "hal/interface.hh"

#include <type_traits>

static_assert(std::is_enum_v<hal::Status>);

namespace application
{
    void init() {}

    void loop() {}
} // namespace application

extern "C"
{
    void application_init(void)
    {
        application::init();
    }

    void application_loop(void)
    {
        application::loop();
    }
} // extern "C"
```

- [x] **Step 3: Check the bridge declarations are valid C and C++**

Run:

```powershell
Get-Content -LiteralPath 'User\application.hh' -Raw
```

Expected: the header has one declaration of each bridge function and the namespace declarations are guarded by `__cplusplus`.

### Task 2: Connect the application entry to STM32Cube `main()`

**Files:**
- Modify: `Core/Src/main.c`

- [x] **Step 1: Add the application include inside the generated user section**

In the `USER CODE BEGIN Includes` section of `Core/Src/main.c`, add:

```c
#include "application.hh"
```

- [x] **Step 2: Initialize the application after peripheral initialization**

In `USER CODE BEGIN 2`, after `MX_GPIO_Init()`, add:

```c
  application_init();
```

- [x] **Step 3: Run the application loop**

In `USER CODE BEGIN 3` inside the infinite loop, add:

```c
    application_loop();
```

- [x] **Step 4: Check the call order**

Run:

```powershell
Select-String -LiteralPath 'Core\Src\main.c' -Pattern 'MX_GPIO_Init|application_init|while \(1\)|application_loop'
```

Expected: `MX_GPIO_Init`, then `application_init`, then the `while (1)` loop containing `application_loop`.

### Task 3: Add C++20 and lull to the CMake target

**Files:**
- Modify: `CMakeLists.txt`

- [x] **Step 1: Enable C++20**

After the existing C language settings, add:

```cmake
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
```

- [x] **Step 2: Add the in-project lull library**

After the project configuration and before the executable sources are configured, add:

```cmake
add_subdirectory(lull-main)
```

- [x] **Step 3: Add the application source and includes**

Replace the empty `target_sources` and `target_include_directories` blocks with:

```cmake
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    User/application.cc
)

target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    User
)
```

- [x] **Step 4: Link lull**

Add `lull` to the existing `target_link_libraries` call:

```cmake
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx
    lull
)
```

- [x] **Step 5: Configure and build with the Release preset**

Run:

```powershell
cmake --preset Release
cmake --build --preset Release
```

Expected: configuration and compilation complete successfully, `bigkeng.elf` is produced, and the C++ source is compiled with C++20.

### Task 4: Verify the final application symbols

**Files:**
- Inspect: `build/Release/bigkeng.elf`
- Inspect: `build/Release/bigkeng.map`

- [x] **Step 1: Confirm the bridge functions are linked**

Run:

```powershell
arm-none-eabi-nm 'build\Release\bigkeng.elf' | Select-String 'application_(init|loop)'
```

Expected: both `application_init` and `application_loop` are present as defined symbols.

- [x] **Step 2: Confirm the C++20 lull source is in the build**

Run:

```powershell
Select-String -LiteralPath 'build\Release\build.ninja' -Pattern 'User[\\/]application.cc|MahonyAHRS.cpp|-std=(c|gnu)\+\+20'
```

Expected: build rules include `User/application.cc`, `MahonyAHRS.cpp`, and a C++20 standard flag.

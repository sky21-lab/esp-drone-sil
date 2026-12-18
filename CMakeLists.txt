cmake_minimum_required(VERSION 3.16)
project(esp_drone_sil LANGUAGES C CXX)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

# Export compile commands for IDE tooling
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# Keep DLL/EXE in a predictable build/bin directory
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin")
set(CMAKE_LIBRARY_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin")
set(CMAKE_ARCHIVE_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/lib")

# ---------------------------------------------------------------------------
# 1. Bundled esp-drone math, DSP, shims, and stripped-down core modules
# ---------------------------------------------------------------------------
file(GLOB DSP_LIB_SOURCES CONFIGURE_DEPENDS
  "${CMAKE_CURRENT_SOURCE_DIR}/third_party/esp_drone/dsp_lib/src/*.c"
)

set(ESP_DRONE_CORE_SOURCES
  third_party/esp_drone/shims/src/sil_shims.c
  third_party/esp_drone/utils/src/num.c
  third_party/esp_drone/utils/src/filter.c
  third_party/esp_drone/core/src/pid.c
  third_party/esp_drone/core/src/outlierFilter.c
  third_party/esp_drone/core/src/kalman_supervisor.c
  third_party/esp_drone/core/src/kalman_core.c
  third_party/esp_drone/core/src/sensfusion6.c
)

add_library(esp_drone_math_core STATIC
  ${DSP_LIB_SOURCES}
  ${ESP_DRONE_CORE_SOURCES}
)

target_include_directories(esp_drone_math_core PUBLIC
  "${CMAKE_CURRENT_SOURCE_DIR}/third_party/esp_drone/shims/include"
  "${CMAKE_CURRENT_SOURCE_DIR}/third_party/esp_drone/dsp_lib/include"
  "${CMAKE_CURRENT_SOURCE_DIR}/third_party/esp_drone/utils/include"
  "${CMAKE_CURRENT_SOURCE_DIR}/third_party/esp_drone/core/include"
)

if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(esp_drone_math_core PRIVATE
    -fno-strict-aliasing
    -Wno-format
    -Wno-unused-parameter
    -Wno-absolute-value
  )
endif()

# ---------------------------------------------------------------------------
# 2. Fixed-wing 6-DOF plant, sensors (MPU6050, QMC5883P, GPS6MV2), FCS & SIL
# ---------------------------------------------------------------------------
add_library(fw_sil_engine STATIC
  src/plant/fw_6dof.c
  src/sensors/mpu6050_sim.c
  src/sensors/qmc5883p_sim.c
  src/sensors/gps_neo6m_sim.c
  src/sensors/sensors_sim.c
  src/fcs/fw_kalman_bridge.c
  src/fcs/fw_stabilizer.c
  src/fcs/fw_waypoint_nav.c
  src/sil/sil_loop.c
)

target_include_directories(fw_sil_engine PUBLIC
  "${CMAKE_CURRENT_SOURCE_DIR}/src/plant"
  "${CMAKE_CURRENT_SOURCE_DIR}/src/sensors"
  "${CMAKE_CURRENT_SOURCE_DIR}/src/fcs"
  "${CMAKE_CURRENT_SOURCE_DIR}/src/sil"
)

target_link_libraries(fw_sil_engine PUBLIC esp_drone_math_core)
if(UNIX)
  target_link_libraries(fw_sil_engine PUBLIC m)
endif()

if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(fw_sil_engine PRIVATE -Wall -Wextra -Wno-unused-parameter)
endif()

# ---------------------------------------------------------------------------
# 3. Shared library for Python ctypes interface
# ---------------------------------------------------------------------------
add_library(esp_drone_sil SHARED
  src/sil/sil_api.cpp
)

set_target_properties(esp_drone_sil PROPERTIES
  PREFIX ""
  OUTPUT_NAME "esp_drone_sil"
)

if(MINGW)
  # Include libwinpthread as well so ctypes can load the DLL without MSYS2 on PATH.
  target_link_options(esp_drone_sil PRIVATE -static)
endif()

target_include_directories(esp_drone_sil PUBLIC
  "${CMAKE_CURRENT_SOURCE_DIR}/src/plant"
  "${CMAKE_CURRENT_SOURCE_DIR}/src/sensors"
  "${CMAKE_CURRENT_SOURCE_DIR}/src/fcs"
  "${CMAKE_CURRENT_SOURCE_DIR}/src/sil"
  "${CMAKE_CURRENT_SOURCE_DIR}/third_party/esp_drone/shims/include"
  "${CMAKE_CURRENT_SOURCE_DIR}/third_party/esp_drone/dsp_lib/include"
  "${CMAKE_CURRENT_SOURCE_DIR}/third_party/esp_drone/utils/include"
  "${CMAKE_CURRENT_SOURCE_DIR}/third_party/esp_drone/core/include"
)

target_link_libraries(esp_drone_sil PRIVATE fw_sil_engine)

# ---------------------------------------------------------------------------
# 4. Standalone C++ CLI & native tests
# ---------------------------------------------------------------------------
add_executable(esp_drone_sil_cli
  src/sil/sil_main.cpp
)
target_link_libraries(esp_drone_sil_cli PRIVATE esp_drone_sil)

enable_testing()
add_executable(test_sil_core
  tests/cpp/test_sil_core.cpp
)
target_link_libraries(test_sil_core PRIVATE fw_sil_engine esp_drone_sil)
add_test(NAME test_sil_core COMMAND test_sil_core)

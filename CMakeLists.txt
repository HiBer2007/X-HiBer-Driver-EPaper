cmake_minimum_required(VERSION 3.20)
project(X-HiBer-Driver-EPaper VERSION 0.1.0 LANGUAGES CXX)

set(XH_EPAPER_LIB_TYPE "OBJECT" CACHE STRING "library type: OBJECT or STATIC")
set_property(CACHE XH_EPAPER_LIB_TYPE PROPERTY STRINGS OBJECT STATIC)
option(XH_EPAPER_ENABLE_HAL1 "Compile STM32 HAL1 BSP when target stm32cubemx exists" ON)
option(XH_EPAPER_BUILD_TESTS "Build host unit tests" OFF)
set(XH_OS_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../X-HiBer-OS" CACHE PATH "X-HiBer-OS root")

add_library(xhiber_epaper ${XH_EPAPER_LIB_TYPE}
    src/xh_epd_core.cpp
)
add_library(XH::epaper ALIAS xhiber_epaper)
target_include_directories(xhiber_epaper PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)
set_target_properties(xhiber_epaper PROPERTIES
    CXX_STANDARD 17 CXX_STANDARD_REQUIRED ON CXX_EXTENSIONS OFF POSITION_INDEPENDENT_CODE OFF)
target_compile_definitions(xhiber_epaper PUBLIC
    XH_EPAPER_VERSION_STRING="${PROJECT_VERSION}")
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(xhiber_epaper PRIVATE -Wall -Wextra -Wpedantic)
endif()
if(TARGET xhiber_os)
    target_link_libraries(xhiber_epaper PUBLIC xhiber_os)
elseif(EXISTS "${XH_OS_ROOT}/Interface/include/xh_def.h")
    target_include_directories(xhiber_epaper PUBLIC "${XH_OS_ROOT}/Interface/include")
endif()

if(XH_EPAPER_ENABLE_HAL1 AND TARGET stm32cubemx)
    target_sources(xhiber_epaper PRIVATE src/xh_epd_bsp_hal.cpp)
    target_compile_definitions(xhiber_epaper PUBLIC XH_EPD_BSP_HAL1=1)
    target_link_libraries(xhiber_epaper PRIVATE stm32cubemx)
    message(STATUS "X-HiBer-Driver-EPaper: HAL1 BSP enabled")
endif()

if(XH_EPAPER_BUILD_TESTS AND NOT CMAKE_CROSSCOMPILING)
    enable_testing()
    add_executable(test_epaper tests/test_drivers.cpp)
    target_link_libraries(test_epaper PRIVATE xhiber_epaper)
    set_target_properties(test_epaper PROPERTIES CXX_STANDARD 17 CXX_STANDARD_REQUIRED ON CXX_EXTENSIONS OFF)
    if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
        target_compile_options(test_epaper PRIVATE -Wall -Wextra -Wpedantic -Werror)
    endif()
    add_test(NAME test_epaper COMMAND test_epaper)
endif()

cmake_minimum_required(VERSION 3.22)

#
# This file is generated only once,
# and is not re-generated if converter is called multiple times.
#
# User is free to modify the file as much as necessary
#

# Setup compiler settings
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)


# Define the build type
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Debug")
endif()

# Set the project name
set(CMAKE_PROJECT_NAME robotrace_v2)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

# Enable CMake support for ASM and C languages
enable_language(C ASM)

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME})

# ログスキーマのプロファイル。1:通常の軽量ログ、0:詳細デバッグ列を含むログ。
# マーカー誤検出の調査時は -DROBOTRACE_LOG_SCHEMA_PROFILE_LIGHT=0 を指定する。
set(ROBOTRACE_LOG_SCHEMA_PROFILE_LIGHT "1" CACHE STRING "1=light log schema, 0=debug log schema")
option(ROBOTRACE_LOG_PERFORMANCE "Collect stopped binary log validation/analysis statistics" OFF)
option(ROBOTRACE_ISR_TIMING "Collect running TIM6 cycle statistics for validation" OFF)
option(ROBOTRACE_BENCH_WHEEL "Build the isolated wheel vibration bench firmware" OFF)
set(ROBOTRACE_BENCH_WHEEL_COMMAND "200" CACHE STRING "Reviewed automatic wheel bench command ceiling (100-step; default 200)")

set(ROBOTRACE_BENCH_WHEEL_SPEED_MM_S "3500" CACHE STRING "Bench hard wheel speed cap (3500 default; 4500 opt-in)")
if(ROBOTRACE_BENCH_WHEEL AND NOT ROBOTRACE_BENCH_WHEEL_SPEED_MM_S MATCHES "^(3500|4500)$")
    message(FATAL_ERROR "Bench hard speed cap must be 3500 or 4500 mm/s")
endif()

set(ROBOTRACE_BENCH_WHEEL_MIN_MV "7500" CACHE STRING "Bench active low-voltage stop (7500 default; 6000 opt-in)")
if(ROBOTRACE_BENCH_WHEEL AND NOT ROBOTRACE_BENCH_WHEEL_MIN_MV MATCHES "^(7500|6000)$")
    message(FATAL_ERROR "Bench low-voltage threshold must be 7500 or 6000 mV")
endif()

option(ROBOTRACE_BENCH_WHEEL_CURRENT "Log onboard left/right current sense in the isolated 0..400 bench" OFF)
if(ROBOTRACE_BENCH_WHEEL_CURRENT AND
   (NOT ROBOTRACE_BENCH_WHEEL OR NOT ROBOTRACE_BENCH_WHEEL_COMMAND STREQUAL "400"))
    message(FATAL_ERROR "Bench current capture requires the isolated wheel bench with ceiling 400")
endif()

execute_process(
    COMMAND git rev-parse --short HEAD
    WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
    OUTPUT_VARIABLE GIT_COMMIT_SHORT
    OUTPUT_STRIP_TRAILING_WHITESPACE
    ERROR_QUIET
)
if(NOT GIT_COMMIT_SHORT)
    set(GIT_COMMIT_SHORT "unknown")
endif()

execute_process(
    COMMAND git branch --show-current
    WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
    OUTPUT_VARIABLE GIT_BRANCH_NAME
    OUTPUT_STRIP_TRAILING_WHITESPACE
    ERROR_QUIET
)
if(NOT GIT_BRANCH_NAME)
    set(GIT_BRANCH_NAME "unknown")
endif()

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user sources here
	${CMAKE_SOURCE_DIR}/Core/Src/battery.c
	${CMAKE_SOURCE_DIR}/Core/Src/benchWheel.c
	${CMAKE_SOURCE_DIR}/Core/Src/BMI088.c
	${CMAKE_SOURCE_DIR}/Core/Src/IMU.c
	${CMAKE_SOURCE_DIR}/Core/Src/slipDetection.c
	${CMAKE_SOURCE_DIR}/Core/Src/control.c
	${CMAKE_SOURCE_DIR}/Core/Src/courseReturn.c
	${CMAKE_SOURCE_DIR}/Core/Src/analysisDisplay.c
	${CMAKE_SOURCE_DIR}/Core/Src/autoRun.c
	${CMAKE_SOURCE_DIR}/Core/Src/runMemory.c
	${CMAKE_SOURCE_DIR}/Core/Src/courseAnalysis.c
	${CMAKE_SOURCE_DIR}/Core/Src/logSource.c
	${CMAKE_SOURCE_DIR}/Core/Src/logTransfer.c
	${CMAKE_SOURCE_DIR}/Core/Src/pathFollower.c
	${CMAKE_SOURCE_DIR}/Core/Src/pathObservation.c
	${CMAKE_SOURCE_DIR}/Core/Src/pathFusion.c
	${CMAKE_SOURCE_DIR}/Core/Src/pathProgress.c
	${CMAKE_SOURCE_DIR}/Core/Src/DWT.c
	${CMAKE_SOURCE_DIR}/Core/Src/emergencyStop.c
	${CMAKE_SOURCE_DIR}/Core/Src/encoder.c
	${CMAKE_SOURCE_DIR}/Core/Src/sd_diskio_spi.c
	${CMAKE_SOURCE_DIR}/Core/Src/sd_functions.c
	${CMAKE_SOURCE_DIR}/Core/Src/sd_spi.c
	${CMAKE_SOURCE_DIR}/Core/Src/lineSensor.c
	${CMAKE_SOURCE_DIR}/Core/Src/main.c
	${CMAKE_SOURCE_DIR}/Core/Src/markerSensor.c
	${CMAKE_SOURCE_DIR}/Core/Src/motor.c
	${CMAKE_SOURCE_DIR}/Core/Src/PIDcontrol.c
	${CMAKE_SOURCE_DIR}/Core/Src/SDcard.c
	${CMAKE_SOURCE_DIR}/Core/Src/setup.c
	${CMAKE_SOURCE_DIR}/Core/Src/ssd1306.c
	${CMAKE_SOURCE_DIR}/Core/Src/ssd1306_fonts.c
	${CMAKE_SOURCE_DIR}/Core/Src/switch.c
	${CMAKE_SOURCE_DIR}/Core/Src/timer.c
	${CMAKE_SOURCE_DIR}/Core/Src/WS2812C.c

)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined include paths
)

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined symbols
    GIT_COMMIT="${GIT_COMMIT_SHORT}"
    GIT_BRANCH="${GIT_BRANCH_NAME}"
    LOG_SCHEMA_PROFILE_LIGHT=${ROBOTRACE_LOG_SCHEMA_PROFILE_LIGHT}
    ROBOTRACE_ISR_TIMING=$<BOOL:${ROBOTRACE_ISR_TIMING}>
    ROBOTRACE_LOG_PERFORMANCE=$<BOOL:${ROBOTRACE_LOG_PERFORMANCE}>
    ROBOTRACE_BENCH_WHEEL=$<BOOL:${ROBOTRACE_BENCH_WHEEL}>
    ROBOTRACE_BENCH_WHEEL_COMMAND=${ROBOTRACE_BENCH_WHEEL_COMMAND}
    ROBOTRACE_BENCH_WHEEL_CURRENT=$<BOOL:${ROBOTRACE_BENCH_WHEEL_CURRENT}>
    $<$<BOOL:${ROBOTRACE_BENCH_WHEEL}>:ROBOTRACE_BENCH_WHEEL_SPEED_MM_S=${ROBOTRACE_BENCH_WHEEL_SPEED_MM_S}>
    $<$<BOOL:${ROBOTRACE_BENCH_WHEEL}>:ROBOTRACE_BENCH_WHEEL_MIN_MV=${ROBOTRACE_BENCH_WHEEL_MIN_MV}>
)

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx

    # Add user defined libraries
)
# Set the linker flags for printf/scanf float support
set(CMAKE_EXE_LINKER_FLAGS "${CMAKE_EXE_LINKER_FLAGS} -u _printf_float -u _scanf_float")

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
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)


# Define the build type
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Debug")
endif()

# Set the project name
set(CMAKE_PROJECT_NAME WeatherKitV2_SensorBoard)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

# Enable CMake support for ASM, C and C++.
enable_language(C CXX ASM)

option(WEATHERKIT_LORA_TEST_MODE "Use standalone LoRa test driver instead of LoRa-ULP" OFF)
option(WEATHERKIT_MESH_USE_GNSS_PPS "Use the GNSS timepulse for the sensor mesh clock" ON)
set(weatherkit_size_opt -Os)
if(NOT WEATHERKIT_LORA_TEST_MODE AND CMAKE_C_COMPILER_ID STREQUAL "GNU" AND CMAKE_CXX_COMPILER_ID STREQUAL "GNU")
    # Cross-module size optimization keeps the mesh image within the STM32U073C8's 64 KiB.
    set(CMAKE_INTERPROCEDURAL_OPTIMIZATION_DEBUG ON)
    set(CMAKE_INTERPROCEDURAL_OPTIMIZATION_RELEASE ON)
    if(CMAKE_CXX_COMPILER_VERSION VERSION_GREATER_EQUAL 12)
        set(weatherkit_size_opt -Oz)
        add_compile_options("$<$<COMPILE_LANGUAGE:C,CXX>:-Oz>")
        add_link_options(-Oz -flto-partition=one)
    endif()
endif()

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME})

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)
set(WEATHERKIT_NODE_ID 0 CACHE STRING "Mesh node ID (0 enrolls using the factory UID)")
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE WEATHERKIT_NODE_ID=${WEATHERKIT_NODE_ID})
if(WEATHERKIT_LORA_TEST_MODE)
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE WEATHERKIT_LORA_TEST_MODE=1)
    target_sources(${CMAKE_PROJECT_NAME} PRIVATE
        App/Drivers/LoRa/LoRaTestDriver.cpp
    )
else()
    add_subdirectory(Middleware/LoRa-ULP)
    # Keep the mesh within the 64 KiB image while retaining Debug symbols.
    target_compile_options(lora_ulp PRIVATE ${weatherkit_size_opt})
    target_compile_definitions(lora_ulp PRIVATE LORA_ULP_EDGE_ONLY)
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
        WEATHERKIT_LORA_TEST_MODE=0
        WEATHERKIT_MESH_USE_GNSS_PPS=$<BOOL:${WEATHERKIT_MESH_USE_GNSS_PPS}>
    )
    target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE Middleware/LoRa-ULP/ports)
    target_link_libraries(${CMAKE_PROJECT_NAME} lora_ulp)
endif()

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    App/AppMain.cpp
    App/Drivers/Common/BusInterfaces.cpp
    App/Drivers/Common/RtosMemory.cpp
    App/Drivers/LoRa/WioSx1262.cpp
    App/Drivers/Gps/MaxM10s.cpp
    App/Drivers/Humidity/Sht4x.cpp
    App/Drivers/Lightning/As3935.cpp
    App/Drivers/Pressure/Lps22hh.cpp
    App/Drivers/Display/Ssd1306Oled.cpp
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    App/Include
)

target_compile_options(${CMAKE_PROJECT_NAME} PRIVATE
    "$<$<COMPILE_LANGUAGE:C,CXX>:-Wall;-Wextra>"
    "$<$<COMPILE_LANGUAGE:CXX>:-fno-exceptions;-fno-rtti>"
)

set(FREERTOS_DIR ${CMAKE_CURRENT_SOURCE_DIR}/Middleware/FreeRTOS)
set(FREERTOS_PORT_DIR ${FREERTOS_DIR}/portable/GCC/ARM_CM0)
add_library(freertos_kernel STATIC
    ${FREERTOS_DIR}/list.c
    ${FREERTOS_DIR}/queue.c
    ${FREERTOS_DIR}/tasks.c
    ${FREERTOS_DIR}/portable/MemMang/heap_4.c
    ${FREERTOS_PORT_DIR}/port.c
    ${FREERTOS_PORT_DIR}/portasm.c
)
target_include_directories(freertos_kernel PUBLIC
    Core/Inc
    ${FREERTOS_DIR}/include
    ${FREERTOS_PORT_DIR}
)
# The generated SysTick handler advances the HAL tick and then calls the RTOS.
target_compile_definitions(freertos_kernel PRIVATE SysTick_Handler=WK_FreeRtosSysTick)

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined symbols
)

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx
    freertos_kernel
)

add_custom_command(TARGET ${CMAKE_PROJECT_NAME} POST_BUILD
    COMMAND ${CMAKE_OBJCOPY} -O binary $<TARGET_FILE:${CMAKE_PROJECT_NAME}>
            ${CMAKE_CURRENT_BINARY_DIR}/${CMAKE_PROJECT_NAME}.bin
    BYPRODUCTS ${CMAKE_CURRENT_BINARY_DIR}/${CMAKE_PROJECT_NAME}.bin
    VERBATIM
)

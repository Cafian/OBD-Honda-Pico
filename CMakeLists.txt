# Generated Cmake Pico project file

cmake_minimum_required(VERSION 3.13)

set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# == DO NOT EDIT THE FOLLOWING LINES for the Raspberry Pi Pico VS Code Extension to work ==
if(WIN32)
    set(USERHOME $ENV{USERPROFILE})
else()
    set(USERHOME $ENV{HOME})
endif()
set(sdkVersion 2.3.1)
set(toolchainVersion 15_2_Rel1)
set(picotoolVersion 2.3.1)
set(picoVscode ${USERHOME}/.pico-sdk/cmake/pico-vscode.cmake)
if (EXISTS ${picoVscode})
    include(${picoVscode})
endif()
# ====================================================================================
set(PICO_BOARD pico CACHE STRING "Board type")

# Pull in Raspberry Pi Pico SDK (must be before project)
include(pico_sdk_import.cmake)

# Importa o FreeRTOS-Kernel
set(FREERTOS_KERNEL_PATH ${CMAKE_CURRENT_LIST_DIR}/FreeRTOS-Kernel)
include(${FREERTOS_KERNEL_PATH}/portable/ThirdParty/GCC/RP2040/FreeRTOS_Kernel_import.cmake)

project(OBD_Honda C CXX ASM)

# Initialise the Raspberry Pi Pico SDK
pico_sdk_init()
include_directories(${CMAKE_CURRENT_LIST_DIR})

add_executable(OBD_Honda OBD_Honda.c)

pico_set_program_name(OBD_Honda "OBD_Honda")
pico_set_program_version(OBD_Honda "0.1")

# Habilita printf via USB e desabilita via UART (reservada para a ECU)
pico_enable_stdio_uart(OBD_Honda 0)
pico_enable_stdio_usb(OBD_Honda 1)

# Bibliotecas do projeto + FreeRTOS
target_link_libraries(OBD_Honda
        pico_stdlib
        hardware_uart
        hardware_i2c
        hardware_pwm
        hardware_timer
        FreeRTOS-Kernel-Heap4
)

# Diretório atual para encontrar FreeRTOSConfig.h e audio_data.h
target_include_directories(OBD_Honda PRIVATE
        ${CMAKE_CURRENT_LIST_DIR}
)

# Obrigatório para gerar o arquivo OBD_Honda.uf2
pico_add_extra_outputs(OBD_Honda)
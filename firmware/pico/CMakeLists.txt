#=====================================================================
# Raspberry Pi Pico W -- accident alert receiver
#
#   export PICO_SDK_PATH=/path/to/pico-sdk
#   cp wifi_config.h.example wifi_config.h   # then edit it
#   mkdir build && cd build
#   cmake .. && make
#
# Produces build/alert_receiver.uf2 -- hold BOOTSEL, plug in, copy over.
#=====================================================================
cmake_minimum_required(VERSION 3.13)

# Pico W, not the standard Pico: the CYW43 Wi-Fi part only exists here.
set(PICO_BOARD pico_w)

include($ENV{PICO_SDK_PATH}/external/pico_sdk_import.cmake)

project(alert_receiver C CXX ASM)
set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)

pico_sdk_init()

add_executable(alert_receiver
    alert_receiver.c
)

target_include_directories(alert_receiver PRIVATE
    ${CMAKE_CURRENT_LIST_DIR}
)

target_link_libraries(alert_receiver
    pico_stdlib
    hardware_uart
    hardware_irq
    # threadsafe_background lets lwIP run off the CYW43 driver's own
    # context, so the main loop is never blocked waiting on the stack.
    pico_cyw43_arch_lwip_threadsafe_background
)

# Diagnostics go out over USB CDC so GP0/GP1 stay dedicated to the
# FPGA link.
pico_enable_stdio_usb(alert_receiver 1)
pico_enable_stdio_uart(alert_receiver 0)

pico_add_extra_outputs(alert_receiver)

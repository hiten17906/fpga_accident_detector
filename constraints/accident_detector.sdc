#=====================================================================
# accident_detector.sdc -- TimeQuest timing constraints
# Target: Terasic DE10-Standard, Cyclone V SoC 5CSXFC6D6F31C6
#=====================================================================

# ---------------------------------------------------------------------
# Primary clock: DE10-Standard CLOCK_50 = 50 MHz -> 20.000 ns period
# ---------------------------------------------------------------------
create_clock -name CLOCK_50 -period 20.000 [get_ports {clk}]

derive_clock_uncertainty

# ---------------------------------------------------------------------
# Asynchronous reset
#
# rst_n comes from a pushbutton and is passed through a two-flop
# synchroniser inside accident_detector_top. The input path itself is
# therefore not timing-critical.
# ---------------------------------------------------------------------
set_false_path -from [get_ports {rst_n}]

# ---------------------------------------------------------------------
# SPI bus to the ADXL345
#
# SCLK is generated internally at 1 MHz by dividing CLOCK_50 by 50, so
# MISO is effectively source-synchronous to our own clock. The master
# samples MISO on the rising SCLK edge, half an SPI period (500 ns)
# after the ADXL345 drives it on the falling edge -- 25x the 20 ns
# system clock period.
#
# That margin is large enough that a false path is safe here. A more
# rigorous flow would replace this with set_input_delay derived from
# the ADXL345 datasheet's SCLK-to-MISO-valid time; do that before
# pushing SPI_HZ anywhere near the part's 5 MHz maximum.
# ---------------------------------------------------------------------
set_false_path -from [get_ports {adxl_miso}]
set_false_path -to   [get_ports {adxl_mosi adxl_sclk adxl_cs_n}]

# ---------------------------------------------------------------------
# UART to the Raspberry Pi Pico W: 115200 baud, ~8.68 us per bit.
# Not timing-critical relative to a 20 ns clock.
# ---------------------------------------------------------------------
set_false_path -to [get_ports {uart_tx_pin}]

# ---------------------------------------------------------------------
# Board indicators
# ---------------------------------------------------------------------
set_false_path -to [get_ports {crash_led ready_led fsm_state[*]}]

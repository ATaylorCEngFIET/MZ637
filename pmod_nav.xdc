
## Clock signal 12 MHz
set_property -dict { PACKAGE_PIN M9    IOSTANDARD LVCMOS33 } [get_ports { i_clk }]
create_clock -add -name sys_clk_pin -period 83.333 -waveform {0 41.667} [get_ports { i_clk }]

## Reset button (directly usable)
set_property -dict { PACKAGE_PIN D2    IOSTANDARD LVCMOS33 } [get_ports { i_rst_n }]

## USB-UART Interface
set_property -dict { PACKAGE_PIN L12   IOSTANDARD LVCMOS33 } [get_ports { o_uart_tx }]

## LED
set_property -dict { PACKAGE_PIN E2    IOSTANDARD LVCMOS33 } [get_ports { o_led }]

## Pmod Header JA - PmodNav connections (Shared SPI bus)
## PmodNav Pinout (directly accessible Pmod connector):
## Pin 1: CS_A/G (Accel/Gyro chip select)
## Pin 2: SDI (MOSI - shared)
## Pin 3: SDO (MISO - shared)
## Pin 4: SPC (SCLK - shared)
## Pin 7: INT (optional)
## Pin 8: DRDY_M (optional)
## Pin 9: CS_M (Magnetometer chip select)
## Pin 10: CS_ALT (Altimeter chip select)

## JA Pin 1 - CS_A/G
set_property -dict { PACKAGE_PIN J2    IOSTANDARD LVCMOS33 } [get_ports { o_cs_ag_n }]
## JA Pin 2 - MOSI (shared)
set_property -dict { PACKAGE_PIN H2    IOSTANDARD LVCMOS33 } [get_ports { o_spi_mosi }]
## JA Pin 3 - MISO (shared)
set_property -dict { PACKAGE_PIN H4    IOSTANDARD LVCMOS33 } [get_ports { i_spi_miso }]
## JA Pin 4 - SCLK (shared)
set_property -dict { PACKAGE_PIN F3    IOSTANDARD LVCMOS33 } [get_ports { o_spi_sclk }]
## JA Pin 9 - CS_M
set_property -dict { PACKAGE_PIN G1    IOSTANDARD LVCMOS33 } [get_ports { o_cs_m_n }]
## JA Pin 10 - CS_ALT
set_property -dict { PACKAGE_PIN F4    IOSTANDARD LVCMOS33 } [get_ports { o_cs_alt_n }]

## Configuration options
set_property CONFIG_VOLTAGE 3.3 [current_design]
set_property CFGBVS VCCO [current_design]
set_property BITSTREAM.GENERAL.COMPRESS TRUE [current_design]
set_property BITSTREAM.CONFIG.CONFIGRATE 33 [current_design]


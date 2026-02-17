-------------------------------------------------------------------------------
-- File       : pmod_nav_top_entity.vhd
-- Author     : Adam Taylor
-- Description: Top-level entity for PmodNav sensor data acquisition system
--              Samples LSM9DS1 (9-axis) and LPS25HB (pressure/temp)
--              Transmits data over UART at 921600 baud
--
--              PmodNav Pinout (2x6 Pmod connector):
--              Pin 1:  CS_A/G    Pin 7:  INT
--              Pin 2:  SDI/MOSI  Pin 8:  DRDY_M
--              Pin 3:  SDO/MISO  Pin 9:  CS_M
--              Pin 4:  SPC/SCLK  Pin 10: CS_ALT
--              Pin 5:  GND       Pin 11: GND
--              Pin 6:  VCC       Pin 12: VCC
-------------------------------------------------------------------------------

LIBRARY ieee;
USE ieee.std_logic_1164.ALL;
USE ieee.numeric_std.ALL;

LIBRARY work;
USE work.pmod_nav_pkg.ALL;

ENTITY pmod_nav_top IS
  GENERIC (
    g_clk_freq      : integer := 12000000;   -- CMOD S7 clock = 12MHz
    g_baud_rate     : integer := 921600;     -- UART baud rate
    g_sample_period : integer := 120000      -- Sample period in clocks (~100Hz)
  );
  PORT (
    -- System
    i_clk           : IN  std_logic;         -- 12MHz clock
    i_rst_n         : IN  std_logic;         -- Active low reset
    -- PmodNav SPI Interface (shared bus)
    o_spi_sclk      : OUT std_logic;         -- Pin 4: SPC (Serial Clock)
    o_spi_mosi      : OUT std_logic;         -- Pin 2: SDI (Master Out Slave In)
    i_spi_miso      : IN  std_logic;         -- Pin 3: SDO (Master In Slave Out)
    -- PmodNav Chip Selects (directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly active low)
    o_cs_ag_n       : OUT std_logic;         -- Pin 1: CS_A/G (Accel/Gyro chip select)
    o_cs_m_n        : OUT std_logic;         -- Pin 9: CS_M (Magnetometer chip select)
    o_cs_alt_n      : OUT std_logic;         -- Pin 10: CS_ALT (Altimeter chip select)
    -- UART
    o_uart_tx       : OUT std_logic;
    -- Status LED
    o_led           : OUT std_logic
  );
END ENTITY pmod_nav_top; 

ARCHITECTURE struct OF pmod_nav_top IS

  ------------------------------------------------------------------------------
  -- Component Declarations
  ------------------------------------------------------------------------------
  COMPONENT sensor_controller IS
    PORT (
      i_clk           : IN  std_logic;
      i_rst_n         : IN  std_logic;
      i_start_read    : IN  std_logic;
      o_data_valid    : OUT std_logic;
      o_busy          : OUT std_logic;
      o_accel_x       : OUT std_logic_vector(15 DOWNTO 0);
      o_accel_y       : OUT std_logic_vector(15 DOWNTO 0);
      o_accel_z       : OUT std_logic_vector(15 DOWNTO 0);
      o_gyro_x        : OUT std_logic_vector(15 DOWNTO 0);
      o_gyro_y        : OUT std_logic_vector(15 DOWNTO 0);
      o_gyro_z        : OUT std_logic_vector(15 DOWNTO 0);
      o_mag_x         : OUT std_logic_vector(15 DOWNTO 0);
      o_mag_y         : OUT std_logic_vector(15 DOWNTO 0);
      o_mag_z         : OUT std_logic_vector(15 DOWNTO 0);
      o_pressure      : OUT std_logic_vector(23 DOWNTO 0);
      o_temperature   : OUT std_logic_vector(15 DOWNTO 0);
      o_spi_sclk      : OUT std_logic;
      o_spi_mosi      : OUT std_logic;
      i_spi_miso      : IN  std_logic;
      o_cs_ag_n       : OUT std_logic;
      o_cs_m_n        : OUT std_logic;
      o_cs_alt_n      : OUT std_logic
    );
  END COMPONENT sensor_controller;

  COMPONENT uart_tx IS
    GENERIC (
      g_clk_freq    : integer := 12000000;
      g_baud_rate   : integer := 921600
    );
    PORT (
      i_clk         : IN  std_logic;
      i_rst_n       : IN  std_logic;
      i_tx_data     : IN  std_logic_vector(7 DOWNTO 0);
      i_tx_valid    : IN  std_logic;
      o_tx_ready    : OUT std_logic;
      o_tx          : OUT std_logic
    );
  END COMPONENT uart_tx;

  COMPONENT packet_formatter IS
    PORT (
      i_clk           : IN  std_logic;
      i_rst_n         : IN  std_logic;
      i_data_valid    : IN  std_logic;
      i_accel_x       : IN  std_logic_vector(15 DOWNTO 0);
      i_accel_y       : IN  std_logic_vector(15 DOWNTO 0);
      i_accel_z       : IN  std_logic_vector(15 DOWNTO 0);
      i_gyro_x        : IN  std_logic_vector(15 DOWNTO 0);
      i_gyro_y        : IN  std_logic_vector(15 DOWNTO 0);
      i_gyro_z        : IN  std_logic_vector(15 DOWNTO 0);
      i_mag_x         : IN  std_logic_vector(15 DOWNTO 0);
      i_mag_y         : IN  std_logic_vector(15 DOWNTO 0);
      i_mag_z         : IN  std_logic_vector(15 DOWNTO 0);
      i_pressure      : IN  std_logic_vector(23 DOWNTO 0);
      i_temperature   : IN  std_logic_vector(15 DOWNTO 0);
      o_tx_data       : OUT std_logic_vector(7 DOWNTO 0);
      o_tx_valid      : OUT std_logic;
      i_tx_ready      : IN  std_logic;
      o_busy          : OUT std_logic
    );
  END COMPONENT packet_formatter;

  ------------------------------------------------------------------------------
  -- Internal Signals
  ------------------------------------------------------------------------------
  -- Sampling control
  SIGNAL s_sample_cnt       : integer RANGE 0 TO g_sample_period-1;
  SIGNAL s_sample_trigger   : std_logic;
  
  -- Controller state machine
  TYPE t_main_state IS (st_idle, st_read_sensors, st_send_packet);
  SIGNAL s_main_state       : t_main_state;
  
  -- Sensor controller signals
  SIGNAL s_sensor_start     : std_logic;
  SIGNAL s_sensor_valid     : std_logic;
  SIGNAL s_sensor_busy      : std_logic;
  SIGNAL s_accel_x          : std_logic_vector(15 DOWNTO 0);
  SIGNAL s_accel_y          : std_logic_vector(15 DOWNTO 0);
  SIGNAL s_accel_z          : std_logic_vector(15 DOWNTO 0);
  SIGNAL s_gyro_x           : std_logic_vector(15 DOWNTO 0);
  SIGNAL s_gyro_y           : std_logic_vector(15 DOWNTO 0);
  SIGNAL s_gyro_z           : std_logic_vector(15 DOWNTO 0);
  SIGNAL s_mag_x            : std_logic_vector(15 DOWNTO 0);
  SIGNAL s_mag_y            : std_logic_vector(15 DOWNTO 0);
  SIGNAL s_mag_z            : std_logic_vector(15 DOWNTO 0);
  SIGNAL s_pressure         : std_logic_vector(23 DOWNTO 0);
  SIGNAL s_temperature      : std_logic_vector(15 DOWNTO 0);
  
  -- Packet formatter signals
  SIGNAL s_pkt_valid        : std_logic;
  SIGNAL s_pkt_busy         : std_logic;
  
  -- UART signals
  SIGNAL s_tx_data          : std_logic_vector(7 DOWNTO 0);
  SIGNAL s_tx_valid         : std_logic;
  SIGNAL s_tx_ready         : std_logic;
  
  -- LED heartbeat
  SIGNAL s_led_cnt          : integer RANGE 0 TO g_clk_freq/2-1;
  SIGNAL s_led              : std_logic;

  -- Power-on reset (auto-deasserts after startup)
  SIGNAL s_por_cnt          : integer RANGE 0 TO 1023 := 0;
  SIGNAL s_por_done         : std_logic := '0';
  SIGNAL s_rst_n            : std_logic;

BEGIN

  ------------------------------------------------------------------------------
  -- Power-On Reset - runs automatically without button press
  -- Button press (i_rst_n active high from CMOD S7) can force reset
  ------------------------------------------------------------------------------
  proc_por : PROCESS(i_clk)
  BEGIN
    IF rising_edge(i_clk) THEN
      IF s_por_cnt < 1023 THEN
        s_por_cnt  <= s_por_cnt + 1;
        s_por_done <= '0';
      ELSE
        s_por_done <= '1';
      END IF;
    END IF;
  END PROCESS proc_por;

  -- Internal reset: active when POR not done OR button pressed
  -- CMOD S7 buttons are active-high, so invert for active-low reset
  s_rst_n <= s_por_done AND (NOT i_rst_n);

  ------------------------------------------------------------------------------
  -- Unified Sensor Controller Instance (shared SPI bus)
  ------------------------------------------------------------------------------
  inst_sensor : sensor_controller
    PORT MAP (
      i_clk           => i_clk,
      i_rst_n         => s_rst_n,
      i_start_read    => s_sensor_start,
      o_data_valid    => s_sensor_valid,
      o_busy          => s_sensor_busy,
      o_accel_x       => s_accel_x,
      o_accel_y       => s_accel_y,
      o_accel_z       => s_accel_z,
      o_gyro_x        => s_gyro_x,
      o_gyro_y        => s_gyro_y,
      o_gyro_z        => s_gyro_z,
      o_mag_x         => s_mag_x,
      o_mag_y         => s_mag_y,
      o_mag_z         => s_mag_z,
      o_pressure      => s_pressure,
      o_temperature   => s_temperature,
      o_spi_sclk      => o_spi_sclk,
      o_spi_mosi      => o_spi_mosi,
      i_spi_miso      => i_spi_miso,
      o_cs_ag_n       => o_cs_ag_n,
      o_cs_m_n        => o_cs_m_n,
      o_cs_alt_n      => o_cs_alt_n
    );

  ------------------------------------------------------------------------------
  -- Packet Formatter Instance
  ------------------------------------------------------------------------------
  inst_packet : packet_formatter
    PORT MAP (
      i_clk           => i_clk,
      i_rst_n         => s_rst_n,
      i_data_valid    => s_pkt_valid,
      i_accel_x       => s_accel_x,
      i_accel_y       => s_accel_y,
      i_accel_z       => s_accel_z,
      i_gyro_x        => s_gyro_x,
      i_gyro_y        => s_gyro_y,
      i_gyro_z        => s_gyro_z,
      i_mag_x         => s_mag_x,
      i_mag_y         => s_mag_y,
      i_mag_z         => s_mag_z,
      i_pressure      => s_pressure,
      i_temperature   => s_temperature,
      o_tx_data       => s_tx_data,
      o_tx_valid      => s_tx_valid,
      i_tx_ready      => s_tx_ready,
      o_busy          => s_pkt_busy
    );

  ------------------------------------------------------------------------------
  -- UART Transmitter Instance
  ------------------------------------------------------------------------------
  inst_uart : uart_tx
    GENERIC MAP (
      g_clk_freq    => g_clk_freq,
      g_baud_rate   => g_baud_rate
    )
    PORT MAP (
      i_clk         => i_clk,
      i_rst_n       => s_rst_n,
      i_tx_data     => s_tx_data,
      i_tx_valid    => s_tx_valid,
      o_tx_ready    => s_tx_ready,
      o_tx          => o_uart_tx
    );

  ------------------------------------------------------------------------------
  -- Sample Rate Generator
  ------------------------------------------------------------------------------
  proc_sample_timer : PROCESS(i_clk, s_rst_n)
  BEGIN
    IF s_rst_n = '0' THEN
      s_sample_cnt     <= 0;
      s_sample_trigger <= '0';
    ELSIF rising_edge(i_clk) THEN
      s_sample_trigger <= '0';
      
      IF s_sample_cnt = g_sample_period - 1 THEN
        s_sample_cnt     <= 0;
        s_sample_trigger <= '1';
      ELSE
        s_sample_cnt <= s_sample_cnt + 1;
      END IF;
    END IF;
  END PROCESS proc_sample_timer;

  ------------------------------------------------------------------------------
  -- Main Control State Machine
  ------------------------------------------------------------------------------
  proc_main_ctrl : PROCESS(i_clk, s_rst_n)
  BEGIN
    IF s_rst_n = '0' THEN
      s_main_state    <= st_idle;
      s_sensor_start  <= '0';
      s_pkt_valid     <= '0';
    ELSIF rising_edge(i_clk) THEN
      s_sensor_start <= '0';
      s_pkt_valid    <= '0';
      
      CASE s_main_state IS
        -----------------------------------------------------------------
        WHEN st_idle =>
          IF s_sample_trigger = '1' AND s_pkt_busy = '0' THEN
            s_main_state   <= st_read_sensors;
            s_sensor_start <= '1';
          END IF;
          
        -----------------------------------------------------------------
        WHEN st_read_sensors =>
          IF s_sensor_valid = '1' THEN
            s_main_state <= st_send_packet;
            s_pkt_valid  <= '1';
          END IF;
          
        -----------------------------------------------------------------
        WHEN st_send_packet =>
          s_main_state <= st_idle;
          
      END CASE;
    END IF;
  END PROCESS proc_main_ctrl;

  ------------------------------------------------------------------------------
  -- LED Heartbeat (toggles at 1Hz)
  ------------------------------------------------------------------------------
  proc_led : PROCESS(i_clk, s_rst_n)
  BEGIN
    IF s_rst_n = '0' THEN
      s_led_cnt <= 0;
      s_led     <= '0';
    ELSIF rising_edge(i_clk) THEN
      IF s_led_cnt = g_clk_freq/2 - 1 THEN
        s_led_cnt <= 0;
        s_led     <= NOT s_led;
      ELSE
        s_led_cnt <= s_led_cnt + 1;
      END IF;
    END IF;
  END PROCESS proc_led;

  -- Output assignment
  o_led <= s_led;

END ARCHITECTURE struct;

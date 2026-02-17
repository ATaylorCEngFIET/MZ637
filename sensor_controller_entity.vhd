-------------------------------------------------------------------------------
-- File       : sensor_controller_entity.vhd
-- Author     : Adam Taylor
-- Description: Unified sensor controller for PmodNav
--              Manages shared SPI bus with 3 chip selects:
--              - CS_AG: LSM9DS1 Accelerometer/Gyroscope
--              - CS_M:  LSM9DS1 Magnetometer
--              - CS_ALT: LPS25HB Pressure/Temperature (Altimeter)
--
--              PmodNav Pinout (2x6 Pmod):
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

ENTITY sensor_controller IS
  PORT (
    i_clk           : IN  std_logic;
    i_rst_n         : IN  std_logic;
    -- Control interface
    i_start_read    : IN  std_logic;
    o_data_valid    : OUT std_logic;
    o_busy          : OUT std_logic;
    -- Sensor data outputs (9-axis from LSM9DS1)
    o_accel_x       : OUT std_logic_vector(15 DOWNTO 0);
    o_accel_y       : OUT std_logic_vector(15 DOWNTO 0);
    o_accel_z       : OUT std_logic_vector(15 DOWNTO 0);
    o_gyro_x        : OUT std_logic_vector(15 DOWNTO 0);
    o_gyro_y        : OUT std_logic_vector(15 DOWNTO 0);
    o_gyro_z        : OUT std_logic_vector(15 DOWNTO 0);
    o_mag_x         : OUT std_logic_vector(15 DOWNTO 0);
    o_mag_y         : OUT std_logic_vector(15 DOWNTO 0);
    o_mag_z         : OUT std_logic_vector(15 DOWNTO 0);
    -- Sensor data outputs (from LPS25HB)
    o_pressure      : OUT std_logic_vector(23 DOWNTO 0);
    o_temperature   : OUT std_logic_vector(15 DOWNTO 0);
    -- Shared SPI interface
    o_spi_sclk      : OUT std_logic;
    o_spi_mosi      : OUT std_logic;
    i_spi_miso      : IN  std_logic;
    -- Chip select outputs (directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly directly direct directly active low)
    o_cs_ag_n       : OUT std_logic;  -- CS for Accel/Gyro (Pin 1)
    o_cs_m_n        : OUT std_logic;  -- CS for Magnetometer (Pin 9)
    o_cs_alt_n      : OUT std_logic   -- CS for Altimeter (Pin 10)
  );
END ENTITY sensor_controller;

ARCHITECTURE rtl OF sensor_controller IS

  -- Component declaration for SPI master
  COMPONENT spi_master IS
    GENERIC (
      g_clk_div     : integer := 4;
      g_data_width  : integer := 8
    );
    PORT (
      i_clk         : IN  std_logic;
      i_rst_n       : IN  std_logic;
      i_start       : IN  std_logic;
      i_tx_data     : IN  std_logic_vector(g_data_width-1 DOWNTO 0);
      o_rx_data     : OUT std_logic_vector(g_data_width-1 DOWNTO 0);
      o_busy        : OUT std_logic;
      o_done        : OUT std_logic;
      o_sclk        : OUT std_logic;
      o_mosi        : OUT std_logic;
      i_miso        : IN  std_logic
    );
  END COMPONENT spi_master;

  -- State machine for sensor reading sequence
  TYPE t_state IS (
    st_idle,
    -- Initialization states
    st_init_reg8_cmd,
    st_init_reg8_data,
    st_init_reg8_wait,
    st_init_reg8_delay,
    st_init_ag_cmd,
    st_init_ag_data,
    st_init_ag_wait,
    st_init_ag_delay,
    st_init_xl_cmd,
    st_init_xl_data,
    st_init_xl_wait,
    st_init_xl_delay,
    st_init_m_cmd,
    st_init_m_data,
    st_init_m_wait,
    st_init_m_delay,
    st_init_alt_cmd,
    st_init_alt_data,
    st_wait_init,
    -- Gyro read states
    st_gyro_cmd,
    st_gyro_read,
    -- Accel read states
    st_accel_cmd,
    st_accel_read,
    -- Mag read states
    st_mag_cmd,
    st_mag_read,
    -- Pressure read states
    st_press_cmd,
    st_press_read,
    -- Temperature read states
    st_temp_cmd,
    st_temp_read,
    -- Done state
    st_done
  );
  
  SIGNAL s_state          : t_state;
  SIGNAL s_byte_cnt       : integer RANGE 0 TO 7;
  SIGNAL s_init_done      : std_logic;
  
  -- SPI master signals
  SIGNAL s_spi_start      : std_logic;
  SIGNAL s_spi_tx_data    : std_logic_vector(7 DOWNTO 0);
  SIGNAL s_spi_rx_data    : std_logic_vector(7 DOWNTO 0);
  SIGNAL s_spi_busy       : std_logic;
  SIGNAL s_spi_done       : std_logic;
  
  -- Chip select signals 
  SIGNAL s_cs_ag_n        : std_logic;
  SIGNAL s_cs_m_n         : std_logic;
  SIGNAL s_cs_alt_n       : std_logic;
  
  -- Data registers
  SIGNAL s_accel_x        : std_logic_vector(15 DOWNTO 0);
  SIGNAL s_accel_y        : std_logic_vector(15 DOWNTO 0);
  SIGNAL s_accel_z        : std_logic_vector(15 DOWNTO 0);
  SIGNAL s_gyro_x         : std_logic_vector(15 DOWNTO 0);
  SIGNAL s_gyro_y         : std_logic_vector(15 DOWNTO 0);
  SIGNAL s_gyro_z         : std_logic_vector(15 DOWNTO 0);
  SIGNAL s_mag_x          : std_logic_vector(15 DOWNTO 0);
  SIGNAL s_mag_y          : std_logic_vector(15 DOWNTO 0);
  SIGNAL s_mag_z          : std_logic_vector(15 DOWNTO 0);
  SIGNAL s_pressure       : std_logic_vector(23 DOWNTO 0);
  SIGNAL s_temperature    : std_logic_vector(15 DOWNTO 0);
  
  -- Wait counter for initialization
  SIGNAL s_wait_cnt       : integer RANGE 0 TO 1000000;
  SIGNAL s_delay_cnt      : integer RANGE 0 TO 255;
  
  -- Inter-transaction delay (CS inactive time, ~10us at 12MHz = 120 cycles)
  CONSTANT c_cs_delay     : integer := 120;
  
  -- LSM9DS1 SPI read bit (bit 7 = 1 for read)
  CONSTANT c_spi_read     : std_logic_vector(7 DOWNTO 0) := x"80";
  -- LSM9DS1 Mag: MS bit for auto-increment
  CONSTANT c_spi_read_inc : std_logic_vector(7 DOWNTO 0) := x"C0";

BEGIN

  ------------------------------------------------------------------------------
  -- SPI Master Instance (directly directly directly directly directly shared bus)
  ------------------------------------------------------------------------------
  inst_spi : spi_master
    GENERIC MAP (
      g_clk_div    => c_spi_clk_div,
      g_data_width => 8
    )
    PORT MAP (
      i_clk        => i_clk,
      i_rst_n      => i_rst_n,
      i_start      => s_spi_start,
      i_tx_data    => s_spi_tx_data,
      o_rx_data    => s_spi_rx_data,
      o_busy       => s_spi_busy,
      o_done       => s_spi_done,
      o_sclk       => o_spi_sclk,
      o_mosi       => o_spi_mosi,
      i_miso       => i_spi_miso
    );

  ------------------------------------------------------------------------------
  -- Main Controller State Machine
  ------------------------------------------------------------------------------
  proc_ctrl : PROCESS(i_clk, i_rst_n)
  BEGIN
    IF i_rst_n = '0' THEN
      s_state       <= st_idle;
      s_byte_cnt    <= 0;
      s_init_done   <= '0';
      s_spi_start   <= '0';
      s_spi_tx_data <= (OTHERS => '0');
      s_cs_ag_n     <= '1';
      s_cs_m_n      <= '1';
      s_cs_alt_n    <= '1';
      s_accel_x     <= (OTHERS => '0');
      s_accel_y     <= (OTHERS => '0');
      s_accel_z     <= (OTHERS => '0');
      s_gyro_x      <= (OTHERS => '0');
      s_gyro_y      <= (OTHERS => '0');
      s_gyro_z      <= (OTHERS => '0');
      s_mag_x       <= (OTHERS => '0');
      s_mag_y       <= (OTHERS => '0');
      s_mag_z       <= (OTHERS => '0');
      s_pressure    <= (OTHERS => '0');
      s_temperature <= (OTHERS => '0');
      s_wait_cnt    <= 0;
      s_delay_cnt   <= 0;
      o_data_valid  <= '0';
      o_busy        <= '0';
      
    ELSIF rising_edge(i_clk) THEN
      s_spi_start  <= '0';
      o_data_valid <= '0';
      
      CASE s_state IS
        -----------------------------------------------------------------
        WHEN st_idle =>
          o_busy     <= '0';
          s_cs_ag_n  <= '1';
          s_cs_m_n   <= '1';
          s_cs_alt_n <= '1';
          
          IF i_start_read = '1' THEN
            o_busy <= '1';
            IF s_init_done = '0' THEN
              s_state <= st_init_reg8_cmd;
            ELSE
              s_state    <= st_gyro_cmd;
              s_byte_cnt <= 0;
            END IF;
          END IF;
          
        -----------------------------------------------------------------
        -- Initialize CTRL_REG8: Enable auto-increment (IF_INC bit)
        -----------------------------------------------------------------
        WHEN st_init_reg8_cmd =>
          s_cs_ag_n <= '0';  -- Select Accel/Gyro
          IF s_spi_busy = '0' THEN
            s_spi_tx_data <= c_reg_ctrl_reg8;  -- CTRL_REG8 = 0x22
            s_spi_start   <= '1';
            s_state       <= st_init_reg8_data;
          END IF;
          
        WHEN st_init_reg8_data =>
          IF s_spi_done = '1' THEN
            -- IF_INC=1 (bit 2), BDU=1 (bit 6) for block data update
            s_spi_tx_data <= x"44";  -- 0100 0100 = IF_INC + BDU
            s_spi_start   <= '1';
            s_state       <= st_init_reg8_wait;
          END IF;
          
        WHEN st_init_reg8_wait =>
          IF s_spi_done = '1' THEN
            s_cs_ag_n   <= '1';  -- Deselect after data byte completes
            s_delay_cnt <= 0;
            s_state     <= st_init_reg8_delay;
          END IF;
          
        WHEN st_init_reg8_delay =>
          IF s_delay_cnt < c_cs_delay THEN
            s_delay_cnt <= s_delay_cnt + 1;
          ELSE
            s_state <= st_init_ag_cmd;
          END IF;
          
        -----------------------------------------------------------------
        -- Initialize Accel/Gyro: Write CTRL_REG1_G = 0x60 (238Hz ODR)
        -----------------------------------------------------------------
        WHEN st_init_ag_cmd =>
          IF s_spi_busy = '0' THEN
            s_cs_ag_n     <= '0';  -- Select
            s_spi_tx_data <= c_reg_ctrl_reg1_g;  -- Register address
            s_spi_start   <= '1';
            s_state       <= st_init_ag_data;
          END IF;
          
        WHEN st_init_ag_data =>
          IF s_spi_done = '1' THEN
            s_spi_tx_data <= x"60";  -- ODR = 238Hz, full scale = 245dps
            s_spi_start   <= '1';
            s_state       <= st_init_ag_wait;
          END IF;
          
        WHEN st_init_ag_wait =>
          IF s_spi_done = '1' THEN
            s_cs_ag_n   <= '1';  -- Deselect after data byte completes
            s_delay_cnt <= 0;
            s_state     <= st_init_ag_delay;
          END IF;
          
        WHEN st_init_ag_delay =>
          IF s_delay_cnt < c_cs_delay THEN
            s_delay_cnt <= s_delay_cnt + 1;
          ELSE
            s_state <= st_init_xl_cmd;
          END IF;
          
        -----------------------------------------------------------------
        -- Initialize Accelerometer: Write CTRL_REG6_XL = 0x80 (238Hz, ±2g)
        -----------------------------------------------------------------
        WHEN st_init_xl_cmd =>
          IF s_spi_busy = '0' THEN
            s_cs_ag_n     <= '0';  -- Select
            s_spi_tx_data <= c_reg_ctrl_reg6_xl;  -- Accel control register
            s_spi_start   <= '1';
            s_state       <= st_init_xl_data;
          END IF;
          
        WHEN st_init_xl_data =>
          IF s_spi_done = '1' THEN
            s_spi_tx_data <= x"80";  -- ODR = 238Hz, FS = ±2g
            s_spi_start   <= '1';
            s_state       <= st_init_xl_wait;
          END IF;
          
        WHEN st_init_xl_wait =>
          IF s_spi_done = '1' THEN
            s_cs_ag_n   <= '1';  -- Deselect after data byte completes
            s_delay_cnt <= 0;
            s_state     <= st_init_xl_delay;
          END IF;
          
        WHEN st_init_xl_delay =>
          IF s_delay_cnt < c_cs_delay THEN
            s_delay_cnt <= s_delay_cnt + 1;
          ELSE
            s_state <= st_init_m_cmd;
          END IF;
          
        -----------------------------------------------------------------
        -- Initialize Magnetometer: Write CTRL_REG1_M
        -----------------------------------------------------------------
        WHEN st_init_m_cmd =>
          IF s_spi_busy = '0' THEN
            s_cs_m_n      <= '0';  -- Select Magnetometer
            s_spi_tx_data <= c_reg_ctrl_reg1_m;
            s_spi_start   <= '1';
            s_state       <= st_init_m_data;
          END IF;
          
        WHEN st_init_m_data =>
          IF s_spi_done = '1' THEN
            s_spi_tx_data <= x"70";  -- High performance, 80Hz ODR
            s_spi_start   <= '1';
            s_state       <= st_init_m_wait;
          END IF;
          
        WHEN st_init_m_wait =>
          IF s_spi_done = '1' THEN
            s_cs_m_n    <= '1';  -- Deselect after data byte completes
            s_delay_cnt <= 0;
            s_state     <= st_init_m_delay;
          END IF;
          
        WHEN st_init_m_delay =>
          IF s_delay_cnt < c_cs_delay THEN
            s_delay_cnt <= s_delay_cnt + 1;
          ELSE
            s_state <= st_init_alt_cmd;
          END IF;
          
        -----------------------------------------------------------------
        -- Initialize Altimeter: Write CTRL_REG1 = 0xC0
        -----------------------------------------------------------------
        WHEN st_init_alt_cmd =>
          IF s_spi_busy = '0' THEN
            s_cs_alt_n    <= '0';  -- Select Altimeter
            s_spi_tx_data <= c_reg_ctrl_reg1_lps;
            s_spi_start   <= '1';
            s_state       <= st_init_alt_data;
          END IF;
          
        WHEN st_init_alt_data =>
          IF s_spi_done = '1' THEN
            s_spi_tx_data <= x"C0";  -- Power on, 25Hz ODR
            s_spi_start   <= '1';
            s_state       <= st_wait_init;
            s_wait_cnt    <= 0;
          END IF;
          
        -----------------------------------------------------------------
        WHEN st_wait_init =>
          IF s_spi_done = '1' THEN
            s_cs_alt_n <= '1';  -- Deselect all
          END IF;
          IF s_wait_cnt < 12000 THEN  -- ~1ms at 12MHz for sensor stabilization
            s_wait_cnt <= s_wait_cnt + 1;
          ELSE
            s_init_done <= '1';
            s_state     <= st_gyro_cmd;
            s_byte_cnt  <= 0;
          END IF;
          
        -----------------------------------------------------------------
        -- Read Gyroscope (6 bytes from OUT_X_L_G = 0x18)
        -- LSM9DS1 AG uses 7-bit address (bits 6:0), auto-inc via IF_INC in CTRL_REG8
        -----------------------------------------------------------------
        WHEN st_gyro_cmd =>
          s_cs_ag_n <= '0';  -- Select Accel/Gyro
          IF s_spi_busy = '0' THEN
            s_spi_tx_data <= c_spi_read OR c_reg_out_x_l_g;  -- 0x80 | addr (IF_INC handles auto-inc)
            s_spi_start   <= '1';
            s_state       <= st_gyro_read;
            s_byte_cnt    <= 0;
          END IF;
          
        WHEN st_gyro_read =>
          IF s_spi_done = '1' THEN
            -- First byte is dummy from command
            IF s_byte_cnt > 0 THEN
              CASE s_byte_cnt IS
                WHEN 1 => s_gyro_x(7 DOWNTO 0)  <= s_spi_rx_data;
                WHEN 2 => s_gyro_x(15 DOWNTO 8) <= s_spi_rx_data;
                WHEN 3 => s_gyro_y(7 DOWNTO 0)  <= s_spi_rx_data;
                WHEN 4 => s_gyro_y(15 DOWNTO 8) <= s_spi_rx_data;
                WHEN 5 => s_gyro_z(7 DOWNTO 0)  <= s_spi_rx_data;
                WHEN 6 => s_gyro_z(15 DOWNTO 8) <= s_spi_rx_data;
                WHEN OTHERS => NULL;
              END CASE;
            END IF;
            
            IF s_byte_cnt < 6 THEN
              s_spi_tx_data <= x"00";  -- Dummy byte to clock in data
              s_spi_start   <= '1';
              s_byte_cnt    <= s_byte_cnt + 1;
            ELSE
              s_cs_ag_n  <= '1';  -- Deselect
              s_state    <= st_accel_cmd;
              s_byte_cnt <= 0;
            END IF;
          END IF;
          
        -----------------------------------------------------------------
        -- Read Accelerometer (6 bytes from OUT_X_L_XL = 0x28)
        -- LSM9DS1 AG uses 7-bit address (bits 6:0), auto-inc via IF_INC in CTRL_REG8
        -----------------------------------------------------------------
        WHEN st_accel_cmd =>
          s_cs_ag_n <= '0';  -- Select Accel/Gyro
          IF s_spi_busy = '0' THEN
            s_spi_tx_data <= c_spi_read OR c_reg_out_x_l_xl;  -- 0x80 | addr (IF_INC handles auto-inc)
            s_spi_start   <= '1';
            s_state       <= st_accel_read;
            s_byte_cnt    <= 0;
          END IF;
          
        WHEN st_accel_read =>
          IF s_spi_done = '1' THEN
            IF s_byte_cnt > 0 THEN
              CASE s_byte_cnt IS
                WHEN 1 => s_accel_x(7 DOWNTO 0)  <= s_spi_rx_data;
                WHEN 2 => s_accel_x(15 DOWNTO 8) <= s_spi_rx_data;
                WHEN 3 => s_accel_y(7 DOWNTO 0)  <= s_spi_rx_data;
                WHEN 4 => s_accel_y(15 DOWNTO 8) <= s_spi_rx_data;
                WHEN 5 => s_accel_z(7 DOWNTO 0)  <= s_spi_rx_data;
                WHEN 6 => s_accel_z(15 DOWNTO 8) <= s_spi_rx_data;
                WHEN OTHERS => NULL;
              END CASE;
            END IF;
            
            IF s_byte_cnt < 6 THEN
              s_spi_tx_data <= x"00";
              s_spi_start   <= '1';
              s_byte_cnt    <= s_byte_cnt + 1;
            ELSE
              s_cs_ag_n  <= '1';
              s_state    <= st_mag_cmd;
              s_byte_cnt <= 0;
            END IF;
          END IF;
          
        -----------------------------------------------------------------
        -- Read Magnetometer (6 bytes from OUT_X_L_M = 0x28)
        -----------------------------------------------------------------
        WHEN st_mag_cmd =>
          s_cs_m_n <= '0';  -- Select Magnetometer
          IF s_spi_busy = '0' THEN
            s_spi_tx_data <= c_spi_read_inc OR c_reg_out_x_l_m;  -- Read with MS for auto-inc
            s_spi_start   <= '1';
            s_state       <= st_mag_read;
            s_byte_cnt    <= 0;
          END IF;
          
        WHEN st_mag_read =>
          IF s_spi_done = '1' THEN
            IF s_byte_cnt > 0 THEN
              CASE s_byte_cnt IS
                WHEN 1 => s_mag_x(7 DOWNTO 0)  <= s_spi_rx_data;
                WHEN 2 => s_mag_x(15 DOWNTO 8) <= s_spi_rx_data;
                WHEN 3 => s_mag_y(7 DOWNTO 0)  <= s_spi_rx_data;
                WHEN 4 => s_mag_y(15 DOWNTO 8) <= s_spi_rx_data;
                WHEN 5 => s_mag_z(7 DOWNTO 0)  <= s_spi_rx_data;
                WHEN 6 => s_mag_z(15 DOWNTO 8) <= s_spi_rx_data;
                WHEN OTHERS => NULL;
              END CASE;
            END IF;
            
            IF s_byte_cnt < 6 THEN
              s_spi_tx_data <= x"00";
              s_spi_start   <= '1';
              s_byte_cnt    <= s_byte_cnt + 1;
            ELSE
              s_cs_m_n   <= '1';
              s_state    <= st_press_cmd;
              s_byte_cnt <= 0;
            END IF;
          END IF;
          
        -----------------------------------------------------------------
        -- Read Pressure (3 bytes from PRESS_OUT_XL = 0x28)
        -----------------------------------------------------------------
        WHEN st_press_cmd =>
          s_cs_alt_n <= '0';  -- Select Altimeter
          IF s_spi_busy = '0' THEN
            -- LPS25HB needs auto-increment bit (bit 6) for multi-byte reads
            s_spi_tx_data <= c_spi_read_inc OR c_reg_press_out_xl;
            s_spi_start   <= '1';
            s_state       <= st_press_read;
            s_byte_cnt    <= 0;
          END IF;
          
        WHEN st_press_read =>
          IF s_spi_done = '1' THEN
            IF s_byte_cnt > 0 THEN
              CASE s_byte_cnt IS
                WHEN 1 => s_pressure(7 DOWNTO 0)   <= s_spi_rx_data;
                WHEN 2 => s_pressure(15 DOWNTO 8)  <= s_spi_rx_data;
                WHEN 3 => s_pressure(23 DOWNTO 16) <= s_spi_rx_data;
                WHEN OTHERS => NULL;
              END CASE;
            END IF;
            
            IF s_byte_cnt < 3 THEN
              s_spi_tx_data <= x"00";
              s_spi_start   <= '1';
              s_byte_cnt    <= s_byte_cnt + 1;
            ELSE
              s_cs_alt_n <= '1';
              s_state    <= st_temp_cmd;
              s_byte_cnt <= 0;
            END IF;
          END IF;
          
        -----------------------------------------------------------------
        -- Read Temperature (2 bytes from TEMP_OUT_L = 0x2B)
        -----------------------------------------------------------------
        WHEN st_temp_cmd =>
          s_cs_alt_n <= '0';  -- Select Altimeter
          IF s_spi_busy = '0' THEN
            -- LPS25HB needs auto-increment bit (bit 6) for multi-byte reads
            s_spi_tx_data <= c_spi_read_inc OR c_reg_temp_out_l;
            s_spi_start   <= '1';
            s_state       <= st_temp_read;
            s_byte_cnt    <= 0;
          END IF;
          
        WHEN st_temp_read =>
          IF s_spi_done = '1' THEN
            IF s_byte_cnt > 0 THEN
              CASE s_byte_cnt IS
                WHEN 1 => s_temperature(7 DOWNTO 0)  <= s_spi_rx_data;
                WHEN 2 => s_temperature(15 DOWNTO 8) <= s_spi_rx_data;
                WHEN OTHERS => NULL;
              END CASE;
            END IF;
            
            IF s_byte_cnt < 2 THEN
              s_spi_tx_data <= x"00";
              s_spi_start   <= '1';
              s_byte_cnt    <= s_byte_cnt + 1;
            ELSE
              s_cs_alt_n <= '1';
              s_state    <= st_done;
            END IF;
          END IF;
          
        -----------------------------------------------------------------
        WHEN st_done =>
          o_data_valid <= '1';
          s_state      <= st_idle;
          
      END CASE;
    END IF;
  END PROCESS proc_ctrl;

  ------------------------------------------------------------------------------
  -- Output Assignments
  ------------------------------------------------------------------------------
  o_cs_ag_n     <= s_cs_ag_n;
  o_cs_m_n      <= s_cs_m_n;
  o_cs_alt_n    <= s_cs_alt_n;
  o_accel_x     <= s_accel_x;
  o_accel_y     <= s_accel_y;
  o_accel_z     <= s_accel_z;
  o_gyro_x      <= s_gyro_x;
  o_gyro_y      <= s_gyro_y;
  o_gyro_z      <= s_gyro_z;
  o_mag_x       <= s_mag_x;
  o_mag_y       <= s_mag_y;
  o_mag_z       <= s_mag_z;
  o_pressure    <= s_pressure;
  o_temperature <= s_temperature;

END ARCHITECTURE rtl;

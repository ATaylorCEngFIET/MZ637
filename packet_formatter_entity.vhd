-------------------------------------------------------------------------------
-- File       : packet_formatter_entity.vhd
-- Author     : Adam Taylor
-- Description: Formats sensor data into binary packets for UART transmission
--              Packet format: [Header][Gyro XYZ][Accel XYZ][Mag XYZ][Pressure][Temp]
--              Total: 1 + 6 + 6 + 6 + 3 + 2 = 24 bytes
-------------------------------------------------------------------------------

LIBRARY ieee;
USE ieee.std_logic_1164.ALL;
USE ieee.numeric_std.ALL;

LIBRARY work;
USE work.pmod_nav_pkg.ALL;

ENTITY packet_formatter IS
  PORT (
    i_clk           : IN  std_logic;
    i_rst_n         : IN  std_logic;
    -- Data input interface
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
    -- UART TX interface
    o_tx_data       : OUT std_logic_vector(7 DOWNTO 0);
    o_tx_valid      : OUT std_logic;
    i_tx_ready      : IN  std_logic;
    -- Status
    o_busy          : OUT std_logic
  );
END ENTITY packet_formatter;

ARCHITECTURE rtl OF packet_formatter IS

  -- Packet size constants
  CONSTANT c_packet_size : integer := 24;  -- Total packet bytes
  
  -- State machine
  TYPE t_state IS (st_idle, st_send_byte, st_wait_ready);
  
  SIGNAL s_state        : t_state;
  SIGNAL s_byte_idx     : integer RANGE 0 TO c_packet_size-1;
  
  -- Latched data
  SIGNAL s_accel_x      : std_logic_vector(15 DOWNTO 0);
  SIGNAL s_accel_y      : std_logic_vector(15 DOWNTO 0);
  SIGNAL s_accel_z      : std_logic_vector(15 DOWNTO 0);
  SIGNAL s_gyro_x       : std_logic_vector(15 DOWNTO 0);
  SIGNAL s_gyro_y       : std_logic_vector(15 DOWNTO 0);
  SIGNAL s_gyro_z       : std_logic_vector(15 DOWNTO 0);
  SIGNAL s_mag_x        : std_logic_vector(15 DOWNTO 0);
  SIGNAL s_mag_y        : std_logic_vector(15 DOWNTO 0);
  SIGNAL s_mag_z        : std_logic_vector(15 DOWNTO 0);
  SIGNAL s_pressure     : std_logic_vector(23 DOWNTO 0);
  SIGNAL s_temperature  : std_logic_vector(15 DOWNTO 0);
  
  SIGNAL s_tx_data      : std_logic_vector(7 DOWNTO 0);
  SIGNAL s_tx_valid     : std_logic;

BEGIN

  ------------------------------------------------------------------------------
  -- Packet Formatter State Machine
  ------------------------------------------------------------------------------
  proc_formatter : PROCESS(i_clk, i_rst_n)
  BEGIN
    IF i_rst_n = '0' THEN
      s_state       <= st_idle;
      s_byte_idx    <= 0;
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
      s_tx_data     <= (OTHERS => '0');
      s_tx_valid    <= '0';
      o_busy        <= '0';
      
    ELSIF rising_edge(i_clk) THEN
      s_tx_valid <= '0';
      
      CASE s_state IS
        -----------------------------------------------------------------
        WHEN st_idle =>
          o_busy <= '0';
          
          IF i_data_valid = '1' THEN
            -- Latch all data
            s_accel_x     <= i_accel_x;
            s_accel_y     <= i_accel_y;
            s_accel_z     <= i_accel_z;
            s_gyro_x      <= i_gyro_x;
            s_gyro_y      <= i_gyro_y;
            s_gyro_z      <= i_gyro_z;
            s_mag_x       <= i_mag_x;
            s_mag_y       <= i_mag_y;
            s_mag_z       <= i_mag_z;
            s_pressure    <= i_pressure;
            s_temperature <= i_temperature;
            s_byte_idx    <= 0;
            s_state       <= st_send_byte;
            o_busy        <= '1';
          END IF;
          
        -----------------------------------------------------------------
        WHEN st_send_byte =>
          IF i_tx_ready = '1' THEN
            -- Select byte based on index
            CASE s_byte_idx IS
              -- Header
              WHEN 0  => s_tx_data <= c_packet_header;
              -- Gyro X (little endian)
              WHEN 1  => s_tx_data <= s_gyro_x(7 DOWNTO 0);
              WHEN 2  => s_tx_data <= s_gyro_x(15 DOWNTO 8);
              -- Gyro Y
              WHEN 3  => s_tx_data <= s_gyro_y(7 DOWNTO 0);
              WHEN 4  => s_tx_data <= s_gyro_y(15 DOWNTO 8);
              -- Gyro Z
              WHEN 5  => s_tx_data <= s_gyro_z(7 DOWNTO 0);
              WHEN 6  => s_tx_data <= s_gyro_z(15 DOWNTO 8);
              -- Accel X
              WHEN 7  => s_tx_data <= s_accel_x(7 DOWNTO 0);
              WHEN 8  => s_tx_data <= s_accel_x(15 DOWNTO 8);
              -- Accel Y
              WHEN 9  => s_tx_data <= s_accel_y(7 DOWNTO 0);
              WHEN 10 => s_tx_data <= s_accel_y(15 DOWNTO 8);
              -- Accel Z
              WHEN 11 => s_tx_data <= s_accel_z(7 DOWNTO 0);
              WHEN 12 => s_tx_data <= s_accel_z(15 DOWNTO 8);
              -- Mag X
              WHEN 13 => s_tx_data <= s_mag_x(7 DOWNTO 0);
              WHEN 14 => s_tx_data <= s_mag_x(15 DOWNTO 8);
              -- Mag Y
              WHEN 15 => s_tx_data <= s_mag_y(7 DOWNTO 0);
              WHEN 16 => s_tx_data <= s_mag_y(15 DOWNTO 8);
              -- Mag Z
              WHEN 17 => s_tx_data <= s_mag_z(7 DOWNTO 0);
              WHEN 18 => s_tx_data <= s_mag_z(15 DOWNTO 8);
              -- Pressure (24-bit, little endian)
              WHEN 19 => s_tx_data <= s_pressure(7 DOWNTO 0);
              WHEN 20 => s_tx_data <= s_pressure(15 DOWNTO 8);
              WHEN 21 => s_tx_data <= s_pressure(23 DOWNTO 16);
              -- Temperature (16-bit)
              WHEN 22 => s_tx_data <= s_temperature(7 DOWNTO 0);
              WHEN 23 => s_tx_data <= s_temperature(15 DOWNTO 8);
              WHEN OTHERS => s_tx_data <= x"00";
            END CASE;
            
            s_tx_valid <= '1';
            s_state    <= st_wait_ready;
          END IF;
          
        -----------------------------------------------------------------
        WHEN st_wait_ready =>
          IF i_tx_ready = '0' THEN
            -- TX started, wait for it to become ready again
            IF s_byte_idx < c_packet_size - 1 THEN
              s_byte_idx <= s_byte_idx + 1;
              s_state    <= st_send_byte;
            ELSE
              s_state <= st_idle;
            END IF;
          END IF;
          
      END CASE;
    END IF;
  END PROCESS proc_formatter;

  ------------------------------------------------------------------------------
  -- Output Assignments
  ------------------------------------------------------------------------------
  o_tx_data  <= s_tx_data;
  o_tx_valid <= s_tx_valid;

END ARCHITECTURE rtl;

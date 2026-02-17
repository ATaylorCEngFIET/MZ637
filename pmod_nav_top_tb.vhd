-------------------------------------------------------------------------------
-- File       : pmod_nav_top_tb.vhd
-- Author     : Adam Taylor
-- Description: Testbench for PmodNav top-level design
--              Self-checking testbench for Vivado XSIM
--
--              PmodNav uses shared SPI bus with 3 chip selects:
--              - CS_AG: LSM9DS1 Accel/Gyro
--              - CS_M:  LSM9DS1 Magnetometer
--              - CS_ALT: LPS25HB Pressure/Temperature
-------------------------------------------------------------------------------

LIBRARY ieee;
USE ieee.std_logic_1164.ALL;
USE ieee.numeric_std.ALL;

LIBRARY work;
USE work.pmod_nav_pkg.ALL;

ENTITY pmod_nav_top_tb IS
END ENTITY pmod_nav_top_tb;

ARCHITECTURE bench OF pmod_nav_top_tb IS

  ------------------------------------------------------------------------------
  -- Component Under Test
  ------------------------------------------------------------------------------
  COMPONENT pmod_nav_top IS
    GENERIC (
      g_clk_freq      : integer := 12000000;
      g_baud_rate     : integer := 921600;
      g_sample_period : integer := 120000
    );
    PORT (
      i_clk           : IN  std_logic;
      i_rst_n         : IN  std_logic;
      o_spi_sclk      : OUT std_logic;
      o_spi_mosi      : OUT std_logic;
      i_spi_miso      : IN  std_logic;
      o_cs_ag_n       : OUT std_logic;
      o_cs_m_n        : OUT std_logic;
      o_cs_alt_n      : OUT std_logic;
      o_uart_tx       : OUT std_logic;
      o_led           : OUT std_logic
    );
  END COMPONENT pmod_nav_top;

  ------------------------------------------------------------------------------
  -- Test Constants
  ------------------------------------------------------------------------------
  CONSTANT c_clk_period     : time := 83.333 ns;  -- 12 MHz
  CONSTANT c_baud_period    : time := 1085 ns;    -- 921600 baud
  CONSTANT c_sample_period  : integer := 1200;    -- Shorter for simulation
  
  ------------------------------------------------------------------------------
  -- Test Signals
  ------------------------------------------------------------------------------
  -- Clock and reset
  SIGNAL s_clk              : std_logic := '0';
  SIGNAL s_rst_n            : std_logic := '0';
  
  -- Shared SPI interface
  SIGNAL s_spi_sclk         : std_logic;
  SIGNAL s_spi_mosi         : std_logic;
  SIGNAL s_spi_miso         : std_logic := '0';
  
  -- Chip selects
  SIGNAL s_cs_ag_n          : std_logic;
  SIGNAL s_cs_m_n           : std_logic;
  SIGNAL s_cs_alt_n         : std_logic;
  
  -- UART
  SIGNAL s_uart_tx          : std_logic;
  SIGNAL s_led              : std_logic;
  
  -- Test control
  SIGNAL s_sim_done         : std_logic := '0';
  
  -- SPI slave model MISO outputs
  SIGNAL s_ag_miso          : std_logic := '0';
  SIGNAL s_m_miso           : std_logic := '0';
  SIGNAL s_alt_miso         : std_logic := '0';
  
  -- UART RX buffer for checking
  SIGNAL s_rx_byte          : std_logic_vector(7 DOWNTO 0);
  SIGNAL s_rx_valid         : std_logic := '0';
  SIGNAL s_packet_cnt       : integer := 0;
  
  -- Debug counters
  SIGNAL s_sclk_edge_cnt    : integer := 0;
  SIGNAL s_cs_ag_fall_cnt   : integer := 0;
  SIGNAL s_cs_m_fall_cnt    : integer := 0;
  SIGNAL s_cs_alt_fall_cnt  : integer := 0;

BEGIN

  ------------------------------------------------------------------------------
  -- Debug: Count SCLK edges and CS transitions
  ------------------------------------------------------------------------------
  proc_debug : PROCESS
  BEGIN
    WAIT UNTIL s_rst_n = '0';  -- Wait for reset release
    WAIT FOR 100 us;
    REPORT "DEBUG: After 100us - SCLK=" & integer'image(s_sclk_edge_cnt) &
           " AG=" & integer'image(s_cs_ag_fall_cnt) &
           " M=" & integer'image(s_cs_m_fall_cnt) &
           " ALT=" & integer'image(s_cs_alt_fall_cnt);
    WAIT FOR 200 us;
    REPORT "DEBUG: After 300us - SCLK=" & integer'image(s_sclk_edge_cnt) &
           " AG=" & integer'image(s_cs_ag_fall_cnt) &
           " M=" & integer'image(s_cs_m_fall_cnt) &
           " ALT=" & integer'image(s_cs_alt_fall_cnt);
    WAIT FOR 400 us;
    REPORT "DEBUG: After 700us - SCLK=" & integer'image(s_sclk_edge_cnt) &
           " AG=" & integer'image(s_cs_ag_fall_cnt) &
           " M=" & integer'image(s_cs_m_fall_cnt) &
           " ALT=" & integer'image(s_cs_alt_fall_cnt);
    WAIT;
  END PROCESS proc_debug;
  
  proc_count_sclk : PROCESS
  BEGIN
    LOOP
      WAIT UNTIL rising_edge(s_spi_sclk) OR s_sim_done = '1';
      EXIT WHEN s_sim_done = '1';
      s_sclk_edge_cnt <= s_sclk_edge_cnt + 1;
    END LOOP;
    WAIT;
  END PROCESS proc_count_sclk;
  
  proc_count_cs : PROCESS
  BEGIN
    LOOP
      WAIT UNTIL falling_edge(s_cs_ag_n) OR falling_edge(s_cs_m_n) OR falling_edge(s_cs_alt_n) OR s_sim_done = '1';
      EXIT WHEN s_sim_done = '1';
      IF s_cs_ag_n'EVENT AND s_cs_ag_n = '0' THEN
        s_cs_ag_fall_cnt <= s_cs_ag_fall_cnt + 1;
      END IF;
      IF s_cs_m_n'EVENT AND s_cs_m_n = '0' THEN
        s_cs_m_fall_cnt <= s_cs_m_fall_cnt + 1;
      END IF;
      IF s_cs_alt_n'EVENT AND s_cs_alt_n = '0' THEN
        s_cs_alt_fall_cnt <= s_cs_alt_fall_cnt + 1;
      END IF;
    END LOOP;
    WAIT;
  END PROCESS proc_count_cs;

  ------------------------------------------------------------------------------
  -- Clock Generation
  ------------------------------------------------------------------------------
  proc_clk : PROCESS
  BEGIN
    WHILE s_sim_done = '0' LOOP
      s_clk <= '0';
      WAIT FOR c_clk_period / 2;
      s_clk <= '1';
      WAIT FOR c_clk_period / 2;
    END LOOP;
    WAIT;
  END PROCESS proc_clk;

  ------------------------------------------------------------------------------
  -- DUT Instance (reduced sample period for faster simulation)
  ------------------------------------------------------------------------------
  dut : pmod_nav_top
    GENERIC MAP (
      g_clk_freq      => 12000000,
      g_baud_rate     => 921600,
      g_sample_period => c_sample_period
    )
    PORT MAP (
      i_clk           => s_clk,
      i_rst_n         => s_rst_n,
      o_spi_sclk      => s_spi_sclk,
      o_spi_mosi      => s_spi_mosi,
      i_spi_miso      => s_spi_miso,
      o_cs_ag_n       => s_cs_ag_n,
      o_cs_m_n        => s_cs_m_n,
      o_cs_alt_n      => s_cs_alt_n,
      o_uart_tx       => s_uart_tx,
      o_led           => s_led
    );

  ------------------------------------------------------------------------------
  -- MISO multiplexer - select based on which CS is active
  ------------------------------------------------------------------------------
  s_spi_miso <= s_ag_miso  WHEN s_cs_ag_n = '0' ELSE
                s_m_miso   WHEN s_cs_m_n = '0' ELSE
                s_alt_miso WHEN s_cs_alt_n = '0' ELSE
                '0';

  ------------------------------------------------------------------------------
  -- LSM9DS1 Accel/Gyro SPI Slave Model
  ------------------------------------------------------------------------------
  proc_ag_model : PROCESS
    VARIABLE v_bit_cnt  : integer := 0;
    VARIABLE v_rx_data  : std_logic_vector(7 DOWNTO 0);
    VARIABLE v_tx_data  : std_logic_vector(7 DOWNTO 0);
  BEGIN
    LOOP  -- Added loop to handle multiple transactions
      WAIT UNTIL falling_edge(s_cs_ag_n) OR s_sim_done = '1';
      EXIT WHEN s_sim_done = '1';
      
      -- Receive command byte
      v_bit_cnt := 0;
      WHILE v_bit_cnt < 8 AND s_cs_ag_n = '0' LOOP
        WAIT UNTIL rising_edge(s_spi_sclk) OR s_cs_ag_n = '1';
        EXIT WHEN s_cs_ag_n = '1';
        v_rx_data := v_rx_data(6 DOWNTO 0) & s_spi_mosi;
        v_bit_cnt := v_bit_cnt + 1;
      END LOOP;
      
      -- Respond with test data
      v_tx_data := x"12";  -- Fixed test response for AG
      
      WHILE s_cs_ag_n = '0' LOOP
      FOR i IN 7 DOWNTO 0 LOOP
        s_ag_miso <= v_tx_data(i);
        WAIT UNTIL falling_edge(s_spi_sclk) OR s_cs_ag_n = '1';
        EXIT WHEN s_cs_ag_n = '1';
      END LOOP;
      v_tx_data := std_logic_vector(unsigned(v_tx_data) + 1);
    END LOOP;
    
    s_ag_miso <= '0';
    END LOOP;  -- End of outer transaction loop
    WAIT;
  END PROCESS proc_ag_model;

  ------------------------------------------------------------------------------
  -- LSM9DS1 Magnetometer SPI Slave Model
  ------------------------------------------------------------------------------
  proc_m_model : PROCESS
    VARIABLE v_bit_cnt  : integer := 0;
    VARIABLE v_rx_data  : std_logic_vector(7 DOWNTO 0);
    VARIABLE v_tx_data  : std_logic_vector(7 DOWNTO 0);
  BEGIN
    LOOP  -- Handle multiple transactions
      WAIT UNTIL falling_edge(s_cs_m_n) OR s_sim_done = '1';
      EXIT WHEN s_sim_done = '1';
      
      v_bit_cnt := 0;
      WHILE v_bit_cnt < 8 AND s_cs_m_n = '0' LOOP
        WAIT UNTIL rising_edge(s_spi_sclk) OR s_cs_m_n = '1';
        EXIT WHEN s_cs_m_n = '1';
        v_rx_data := v_rx_data(6 DOWNTO 0) & s_spi_mosi;
        v_bit_cnt := v_bit_cnt + 1;
      END LOOP;
    
    v_tx_data := x"34";  -- Fixed test response for Mag
    
    WHILE s_cs_m_n = '0' LOOP
      FOR i IN 7 DOWNTO 0 LOOP
        s_m_miso <= v_tx_data(i);
        WAIT UNTIL falling_edge(s_spi_sclk) OR s_cs_m_n = '1';
        EXIT WHEN s_cs_m_n = '1';
      END LOOP;
      v_tx_data := std_logic_vector(unsigned(v_tx_data) + 1);
    END LOOP;
    
    s_m_miso <= '0';
    END LOOP;  -- End outer transaction loop
    WAIT;
  END PROCESS proc_m_model;

  ------------------------------------------------------------------------------
  -- LPS25HB Altimeter SPI Slave Model
  ------------------------------------------------------------------------------
  proc_alt_model : PROCESS
    VARIABLE v_bit_cnt  : integer := 0;
    VARIABLE v_rx_data  : std_logic_vector(7 DOWNTO 0);
    VARIABLE v_tx_data  : std_logic_vector(7 DOWNTO 0);
  BEGIN
    LOOP  -- Handle multiple transactions
      WAIT UNTIL falling_edge(s_cs_alt_n) OR s_sim_done = '1';
      EXIT WHEN s_sim_done = '1';
      
      v_bit_cnt := 0;
      WHILE v_bit_cnt < 8 AND s_cs_alt_n = '0' LOOP
        WAIT UNTIL rising_edge(s_spi_sclk) OR s_cs_alt_n = '1';
        EXIT WHEN s_cs_alt_n = '1';
        v_rx_data := v_rx_data(6 DOWNTO 0) & s_spi_mosi;
        v_bit_cnt := v_bit_cnt + 1;
      END LOOP;
      
      v_tx_data := x"56";  -- Fixed test response for Alt
      
      WHILE s_cs_alt_n = '0' LOOP
        FOR i IN 7 DOWNTO 0 LOOP
          s_alt_miso <= v_tx_data(i);
          WAIT UNTIL falling_edge(s_spi_sclk) OR s_cs_alt_n = '1';
          EXIT WHEN s_cs_alt_n = '1';
        END LOOP;
        v_tx_data := std_logic_vector(unsigned(v_tx_data) + 1);
      END LOOP;
      
      s_alt_miso <= '0';
    END LOOP;  -- End outer transaction loop
    WAIT;
  END PROCESS proc_alt_model;

  ------------------------------------------------------------------------------
  -- UART RX Monitor - Receives and logs bytes from UART TX
  ------------------------------------------------------------------------------
  proc_uart_rx : PROCESS
    VARIABLE v_byte     : std_logic_vector(7 DOWNTO 0);
    VARIABLE v_byte_cnt : integer := 0;
  BEGIN
    WAIT UNTIL s_rst_n = '1';
    
    LOOP
      -- Wait for start bit
      WAIT UNTIL falling_edge(s_uart_tx);
      WAIT FOR c_baud_period / 2;  -- Sample in middle
      
      -- Check start bit
      IF s_uart_tx = '0' THEN
        -- Receive 8 data bits
        FOR i IN 0 TO 7 LOOP
          WAIT FOR c_baud_period;
          v_byte(i) := s_uart_tx;
        END LOOP;
        
        -- Wait for stop bit
        WAIT FOR c_baud_period;
        
        IF s_uart_tx = '1' THEN
          s_rx_byte  <= v_byte;
          s_rx_valid <= '1';
          WAIT FOR c_clk_period;
          s_rx_valid <= '0';
          
          -- Track packets (header = 0xAA)
          IF v_byte = x"AA" THEN
            s_packet_cnt <= s_packet_cnt + 1;
            REPORT "Received packet header #" & integer'image(s_packet_cnt + 1);
          END IF;
          
          v_byte_cnt := v_byte_cnt + 1;
        ELSE
          REPORT "UART framing error - bad stop bit" SEVERITY warning;
        END IF;
      END IF;
      
      EXIT WHEN s_sim_done = '1';
    END LOOP;
    
    WAIT;
  END PROCESS proc_uart_rx;

  ------------------------------------------------------------------------------
  -- Main Test Stimulus
  ------------------------------------------------------------------------------
  proc_stimulus : PROCESS
  BEGIN
    REPORT "=== PmodNav Testbench Started ===" SEVERITY note;
    
    -- Initial reset (CMOD S7 button is active-high: 1=pressed=reset)
    s_rst_n <= '1';  -- Button pressed = reset active
    WAIT FOR c_clk_period * 10;
    s_rst_n <= '0';  -- Button released = run
    REPORT "Reset released" SEVERITY note;
    
    -- Wait for initialization and first few packets
    -- POR (85us) + init wait (1ms) + SPI init (~300us) + sample period (100us)
    WAIT FOR 2000 us;
    
    -- Check that we received at least one packet
    ASSERT s_packet_cnt > 0
      REPORT "ERROR: No packets received!"
      SEVERITY error;
    
    IF s_packet_cnt > 0 THEN
      REPORT "SUCCESS: Received " & integer'image(s_packet_cnt) & " packet(s)"
        SEVERITY note;
    END IF;
    
    -- Run a bit longer to see more packets
    WAIT FOR 1000 us;
    
    REPORT "=== Testbench Complete ===" SEVERITY note;
    REPORT "Total packets received: " & integer'image(s_packet_cnt) SEVERITY note;
    
    s_sim_done <= '1';
    WAIT;
  END PROCESS proc_stimulus;

END ARCHITECTURE bench;

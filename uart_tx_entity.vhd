-------------------------------------------------------------------------------
-- File       : uart_tx_entity.vhd
-- Author     : Adam Taylor
-- Description: UART Transmitter for 921600 baud
-------------------------------------------------------------------------------

LIBRARY ieee;
USE ieee.std_logic_1164.ALL;
USE ieee.numeric_std.ALL;

ENTITY uart_tx IS
  GENERIC (
    g_clk_freq    : integer := 12000000;  -- System clock frequency
    g_baud_rate   : integer := 921600     -- UART baud rate
  );
  PORT (
    i_clk         : IN  std_logic;
    i_rst_n       : IN  std_logic;
    -- Data interface
    i_tx_data     : IN  std_logic_vector(7 DOWNTO 0);
    i_tx_valid    : IN  std_logic;
    o_tx_ready    : OUT std_logic;
    -- UART interface
    o_tx          : OUT std_logic
  );
END ENTITY uart_tx;

ARCHITECTURE rtl OF uart_tx IS

  -- Calculate clock cycles per bit
  CONSTANT c_clks_per_bit : integer := g_clk_freq / g_baud_rate;
  
  -- State machine type
  TYPE t_state IS (st_idle, st_start, st_data, st_stop);
  
  -- Internal signals
  SIGNAL s_state       : t_state;
  SIGNAL s_clk_cnt     : integer RANGE 0 TO c_clks_per_bit-1;
  SIGNAL s_bit_idx     : integer RANGE 0 TO 7;
  SIGNAL s_tx_data     : std_logic_vector(7 DOWNTO 0);
  SIGNAL s_tx          : std_logic;
  SIGNAL s_ready       : std_logic;

BEGIN

  ------------------------------------------------------------------------------
  -- UART Transmit Process
  ------------------------------------------------------------------------------
  proc_uart_tx : PROCESS(i_clk, i_rst_n)
  BEGIN
    IF i_rst_n = '0' THEN
      s_state   <= st_idle;
      s_clk_cnt <= 0;
      s_bit_idx <= 0;
      s_tx_data <= (OTHERS => '0');
      s_tx      <= '1';
      s_ready   <= '1';
      
    ELSIF rising_edge(i_clk) THEN
      CASE s_state IS
        -----------------------------------------------------------------
        WHEN st_idle =>
          s_tx    <= '1';
          s_ready <= '1';
          
          IF i_tx_valid = '1' THEN
            s_tx_data <= i_tx_data;
            s_state   <= st_start;
            s_ready   <= '0';
            s_clk_cnt <= 0;
          END IF;
          
        -----------------------------------------------------------------
        WHEN st_start =>
          s_tx <= '0';  -- Start bit
          
          IF s_clk_cnt = c_clks_per_bit - 1 THEN
            s_clk_cnt <= 0;
            s_bit_idx <= 0;
            s_state   <= st_data;
          ELSE
            s_clk_cnt <= s_clk_cnt + 1;
          END IF;
          
        -----------------------------------------------------------------
        WHEN st_data =>
          s_tx <= s_tx_data(s_bit_idx);
          
          IF s_clk_cnt = c_clks_per_bit - 1 THEN
            s_clk_cnt <= 0;
            
            IF s_bit_idx = 7 THEN
              s_state <= st_stop;
            ELSE
              s_bit_idx <= s_bit_idx + 1;
            END IF;
          ELSE
            s_clk_cnt <= s_clk_cnt + 1;
          END IF;
          
        -----------------------------------------------------------------
        WHEN st_stop =>
          s_tx <= '1';  -- Stop bit
          
          IF s_clk_cnt = c_clks_per_bit - 1 THEN
            s_state <= st_idle;
          ELSE
            s_clk_cnt <= s_clk_cnt + 1;
          END IF;
          
      END CASE;
    END IF;
  END PROCESS proc_uart_tx;

  ------------------------------------------------------------------------------
  -- Output Assignments
  ------------------------------------------------------------------------------
  o_tx       <= s_tx;
  o_tx_ready <= s_ready;

END ARCHITECTURE rtl;

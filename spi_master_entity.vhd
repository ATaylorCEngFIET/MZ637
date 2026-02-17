-------------------------------------------------------------------------------
-- File       : spi_master_entity.vhd
-- Author     : Adam Taylor
-- Description: SPI Master controller for shared SPI bus
--              SPI Mode 0: CPOL=0 (idle low), CPHA=0 (sample on 1st edge)
--              Fixed timing: sample MISO after rising edge has propagated
-------------------------------------------------------------------------------

LIBRARY ieee;
USE ieee.std_logic_1164.ALL;
USE ieee.numeric_std.ALL;

ENTITY spi_master IS
  GENERIC (
    g_clk_div     : integer := 4;     -- Clock divider for SPI clock
    g_data_width  : integer := 8      -- Data width
  );
  PORT (
    i_clk         : IN  std_logic;
    i_rst_n       : IN  std_logic;
    -- Control interface
    i_start       : IN  std_logic;
    i_tx_data     : IN  std_logic_vector(g_data_width-1 DOWNTO 0);
    o_rx_data     : OUT std_logic_vector(g_data_width-1 DOWNTO 0);
    o_busy        : OUT std_logic;
    o_done        : OUT std_logic;
    -- SPI interface (SCLK, MOSI out; MISO in - CS managed externally)
    o_sclk        : OUT std_logic;
    o_mosi        : OUT std_logic;
    i_miso        : IN  std_logic
  );
END ENTITY spi_master;

ARCHITECTURE rtl OF spi_master IS

  -- State machine - explicit states for proper timing
  TYPE t_state IS (
    st_idle,       -- SCLK=0, waiting for start
    st_setup,      -- SCLK=0, MOSI valid, setup time before rising edge
    st_high,       -- SCLK=1, hold time
    st_sample,     -- SCLK=1, sample MISO (after slave has driven it)
    st_falling,    -- Transition SCLK to 0, prepare next bit
    st_done
  );
  
  -- Internal signals
  SIGNAL s_state        : t_state;
  SIGNAL s_clk_cnt      : integer RANGE 0 TO g_clk_div;
  SIGNAL s_bit_cnt      : integer RANGE 0 TO g_data_width;
  SIGNAL s_sclk         : std_logic;
  SIGNAL s_mosi         : std_logic;
  SIGNAL s_tx_shift_reg : std_logic_vector(g_data_width-1 DOWNTO 0);
  SIGNAL s_rx_shift_reg : std_logic_vector(g_data_width-1 DOWNTO 0);

BEGIN

  ------------------------------------------------------------------------------
  -- SPI Mode 0: CPOL=0, CPHA=0
  -- Timing:
  --   1. MOSI valid while SCLK low (setup)
  --   2. SCLK goes high (slave samples MOSI)
  --   3. Wait while SCLK high (slave drives MISO)
  --   4. Sample MISO while SCLK still high
  --   5. SCLK goes low, change MOSI for next bit
  ------------------------------------------------------------------------------
  proc_spi : PROCESS(i_clk, i_rst_n)
  BEGIN
    IF i_rst_n = '0' THEN
      s_state        <= st_idle;
      s_clk_cnt      <= 0;
      s_bit_cnt      <= 0;
      s_sclk         <= '0';
      s_mosi         <= '0';
      s_tx_shift_reg <= (OTHERS => '0');
      s_rx_shift_reg <= (OTHERS => '0');
      o_done         <= '0';
      o_busy         <= '0';
      
    ELSIF rising_edge(i_clk) THEN
      o_done <= '0';
      
      CASE s_state IS
        -----------------------------------------------------------------
        WHEN st_idle =>
          s_sclk  <= '0';
          o_busy  <= '0';
          
          IF i_start = '1' THEN
            s_tx_shift_reg <= i_tx_data;
            s_mosi         <= i_tx_data(g_data_width-1);  -- MSB first
            s_bit_cnt      <= g_data_width;
            s_clk_cnt      <= 0;
            o_busy         <= '1';
            s_state        <= st_setup;
          END IF;
          
        -----------------------------------------------------------------
        -- SCLK=0, MOSI is valid, wait for setup time
        WHEN st_setup =>
          s_sclk <= '0';
          IF s_clk_cnt < g_clk_div/4 THEN
            s_clk_cnt <= s_clk_cnt + 1;
          ELSE
            s_clk_cnt <= 0;
            s_sclk    <= '1';  -- Rising edge
            s_state   <= st_high;
          END IF;
          
        -----------------------------------------------------------------
        -- SCLK=1, wait (slave is sampling MOSI, will drive MISO)
        WHEN st_high =>
          s_sclk <= '1';
          IF s_clk_cnt < g_clk_div/4 THEN
            s_clk_cnt <= s_clk_cnt + 1;
          ELSE
            s_clk_cnt <= 0;
            s_state   <= st_sample;
          END IF;
          
        -----------------------------------------------------------------
        -- SCLK=1, sample MISO now (slave data is stable)
        WHEN st_sample =>
          s_sclk         <= '1';
          s_rx_shift_reg <= s_rx_shift_reg(g_data_width-2 DOWNTO 0) & i_miso;
          s_bit_cnt      <= s_bit_cnt - 1;
          s_clk_cnt      <= 0;
          s_state        <= st_falling;
          
        -----------------------------------------------------------------
        -- Transition: SCLK going low, prepare next MOSI bit
        WHEN st_falling =>
          s_sclk <= '0';
          IF s_clk_cnt < g_clk_div/4 THEN
            s_clk_cnt <= s_clk_cnt + 1;
          ELSE
            s_clk_cnt <= 0;
            IF s_bit_cnt = 0 THEN
              s_state <= st_done;
            ELSE
              -- Shift and output next bit
              s_tx_shift_reg <= s_tx_shift_reg(g_data_width-2 DOWNTO 0) & '0';
              s_mosi         <= s_tx_shift_reg(g_data_width-2);
              s_state        <= st_setup;
            END IF;
          END IF;
          
        -----------------------------------------------------------------
        WHEN st_done =>
          s_sclk  <= '0';
          o_done  <= '1';
          s_state <= st_idle;
          
      END CASE;
    END IF;
  END PROCESS proc_spi;

  ------------------------------------------------------------------------------
  -- Output Assignments
  ------------------------------------------------------------------------------
  o_sclk    <= s_sclk;
  o_mosi    <= s_mosi;
  o_rx_data <= s_rx_shift_reg;

END ARCHITECTURE rtl;

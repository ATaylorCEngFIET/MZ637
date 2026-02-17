-------------------------------------------------------------------------------
-- File       : pmod_nav_pkg.vhd
-- Author     : Adam Taylor
-- Description: Package containing types and constants for PmodNav design
-------------------------------------------------------------------------------

LIBRARY ieee;
USE ieee.std_logic_1164.ALL;
USE ieee.numeric_std.ALL;

PACKAGE pmod_nav_pkg IS

  ------------------------------------------------------------------------------
  -- Constants
  ------------------------------------------------------------------------------
  -- SPI clock divider (12MHz / 4 = 3MHz SPI clock)
  CONSTANT c_spi_clk_div     : integer := 4;
  
  -- LSM9DS1 Register addresses
  CONSTANT c_reg_ctrl_reg1_g : std_logic_vector(7 DOWNTO 0) := x"10";
  CONSTANT c_reg_ctrl_reg6_xl: std_logic_vector(7 DOWNTO 0) := x"20";
  CONSTANT c_reg_ctrl_reg8   : std_logic_vector(7 DOWNTO 0) := x"22";  -- IF_INC for auto-increment
  CONSTANT c_reg_ctrl_reg1_m : std_logic_vector(7 DOWNTO 0) := x"20";
  CONSTANT c_reg_out_x_l_g   : std_logic_vector(7 DOWNTO 0) := x"18";
  CONSTANT c_reg_out_x_l_xl  : std_logic_vector(7 DOWNTO 0) := x"28";
  CONSTANT c_reg_out_x_l_m   : std_logic_vector(7 DOWNTO 0) := x"28";
  
  -- LPS25HB Register addresses
  CONSTANT c_reg_ctrl_reg1_lps: std_logic_vector(7 DOWNTO 0) := x"20";
  CONSTANT c_reg_press_out_xl: std_logic_vector(7 DOWNTO 0) := x"28";
  CONSTANT c_reg_temp_out_l  : std_logic_vector(7 DOWNTO 0) := x"2B";
  
  -- Packet header byte
  CONSTANT c_packet_header   : std_logic_vector(7 DOWNTO 0) := x"AA";

END PACKAGE pmod_nav_pkg;

PACKAGE BODY pmod_nav_pkg IS
  -- Package body (empty for now)
END PACKAGE BODY pmod_nav_pkg;

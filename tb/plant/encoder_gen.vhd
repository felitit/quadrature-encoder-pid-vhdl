library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use work.pme_pkg.all;

entity encoder_gen is
  generic (
    G_CPR : positive := C_COUNTS_PER_REV
  );
  port (
    theta : in  real;               -- rad
    a     : out std_logic;
    b     : out std_logic;
    cnt   : out integer;            -- referans sayım = floor(theta*G_CPR/(2*pi))
    rst   : in  std_logic := '0'
  );
end entity encoder_gen;

architecture sim of encoder_gen is
  use ieee.math_real.all;
begin

  p_enc : process(theta, rst)
    variable v_prev_c : integer := 0;
    variable v_c      : integer;
    variable v_ph     : integer;
  begin
    if theta = real'left or theta = real'right then
      v_c := 0;
    else
      v_c := integer(floor(theta * real(G_CPR) / MATH_2_PI));
    end if;

    v_ph := v_c mod 4;
    case v_ph is
      when 0 =>
        a <= '0';
        b <= '0';
      when 1 =>
        a <= '1';
        b <= '0';
      when 2 =>
        a <= '1';
        b <= '1';
      when 3 =>
        a <= '0';
        b <= '1';
      when others =>
        a <= '0';
        b <= '0';
    end case;

    cnt <= v_c;

    if rst = '1' then
      v_prev_c := v_c;
    else
      assert abs(v_c - v_prev_c) <= 1
        report "encoder_gen: count skip"
        severity failure;
      v_prev_c := v_c;
    end if;
  end process p_enc;

end architecture sim;

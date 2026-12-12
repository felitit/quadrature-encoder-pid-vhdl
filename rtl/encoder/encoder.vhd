library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use work.pme_pkg.all;

entity encoder is
  generic (
    G_FILT_LEN : positive := C_ENC_FILT_LEN
  );
  port (
    clk     : in  std_logic;
    rst     : in  std_logic;
    a_in    : in  std_logic;
    b_in    : in  std_logic;
    pos_cnt : out pos_cnt_t;
    err     : out std_logic
  );
end entity encoder;

architecture rtl of encoder is

  constant C_INIT_CYCLES : positive := G_FILT_LEN + 3;

  type filt_cnt_arr_t is array (0 to 1) of natural range 0 to G_FILT_LEN - 1;

  -- Bit 1 = channel A, bit 0 = channel B
  signal ab_s1     : std_logic_vector(1 downto 0) := (others => '0');
  signal ab_s2     : std_logic_vector(1 downto 0) := (others => '0');
  signal ab_f      : std_logic_vector(1 downto 0) := (others => '0');
  signal prev_ab   : std_logic_vector(1 downto 0) := (others => '0');
  signal filt_cnt  : filt_cnt_arr_t := (others => 0);
  signal init_cnt  : natural range 0 to C_INIT_CYCLES := C_INIT_CYCLES;
  signal pos_cnt_r : pos_cnt_t := (others => '0');
  signal err_r     : std_logic := '0';

begin

  pos_cnt <= pos_cnt_r;
  err     <= err_r;

  p_enc : process (clk) is
  begin
    if rising_edge(clk) then
      if rst = '1' then
        ab_s1     <= (others => '0');
        ab_s2     <= (others => '0');
        ab_f      <= (others => '0');
        prev_ab   <= (others => '0');
        filt_cnt  <= (others => 0);
        init_cnt  <= C_INIT_CYCLES;
        pos_cnt_r <= (others => '0');
        err_r     <= '0';
      else
        -- 2-FF synchronizer for async quadrature inputs
        ab_s1 <= (1 => a_in, 0 => b_in);
        ab_s2 <= ab_s1;

        -- Per-channel glitch filter: require G_FILT_LEN consecutive clocks
        for ch in 0 to 1 loop
          if ab_s2(ch) = ab_f(ch) then
            filt_cnt(ch) <= 0;
          elsif filt_cnt(ch) = G_FILT_LEN - 1 then
            ab_f(ch)     <= ab_s2(ch);
            filt_cnt(ch) <= 0;
          else
            filt_cnt(ch) <= filt_cnt(ch) + 1;
          end if;
        end loop;

        -- x4 quadrature decoder with post-reset blind window
        prev_ab <= ab_f;
        err_r   <= '0';

        if init_cnt > 0 then
          init_cnt <= init_cnt - 1;
        else
          case (prev_ab & ab_f) is
            -- Forward (+1): 00 -> 10 -> 11 -> 01 -> 00
            when "0010" | "1011" | "1101" | "0100" =>
              pos_cnt_r <= pos_cnt_r + 1;
            -- Backward (-1): 00 -> 01 -> 11 -> 10 -> 00
            when "0001" | "0111" | "1110" | "1000" =>
              pos_cnt_r <= pos_cnt_r - 1;
            -- Invalid simultaneous edge transition: 00 <-> 11, 10 <-> 01
            when "0011" | "1100" | "1001" | "0110" =>
              err_r <= '1';
            when others =>
              null;
          end case;
        end if;
      end if;
    end if;
  end process p_enc;

end architecture rtl;

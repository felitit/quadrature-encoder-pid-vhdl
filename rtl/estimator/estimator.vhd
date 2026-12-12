library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use work.pme_pkg.all;

entity estimator is
  generic (
    G_VEL_WIN   : positive := C_VEL_WIN;
    G_VEL_SCALE : positive := C_VEL_SCALE;
    G_VEL_SHIFT : natural  := C_VEL_SHIFT;
    G_ACC_WIN   : positive := C_ACC_WIN;
    G_ACC_SCALE : positive := C_ACC_SCALE;
    G_ACC_SHIFT : natural  := C_ACC_SHIFT
  );
  port (
    clk     : in  std_logic;
    rst     : in  std_logic;
    ce      : in  std_logic;
    pos_cnt : in  pos_cnt_t;
    pos     : out q16_t;
    vel     : out q16_t;
    acc     : out q16_t;
    valid   : out std_logic
  );
end entity estimator;

architecture rtl of estimator is
  type state_t is (
    ST_IDLE,
    ST_VEL_PROD,
    ST_VEL_IIR,
    ST_ACC_PROD,
    ST_ACC_IIR
  );

  type hist_p_t is array (0 to G_VEL_WIN - 1) of pos_cnt_t;
  type hist_v_t is array (0 to G_ACC_WIN - 1) of q16_t;

  constant C_ACC_V_W     : positive := 33 + G_VEL_SHIFT;
  constant C_ACC_A_W     : positive := 33 + G_ACC_SHIFT;
  constant C_VEL_SCALE_S : signed(31 downto 0) := to_signed(G_VEL_SCALE, 32);
  constant C_ACC_SCALE_S : signed(31 downto 0) := to_signed(G_ACC_SCALE, 32);

  signal state    : state_t;
  signal first    : std_logic;
  signal hist_p   : hist_p_t;
  signal hist_v   : hist_v_t;
  signal acc_v    : signed(C_ACC_V_W - 1 downto 0);
  signal acc_a    : signed(C_ACC_A_W - 1 downto 0);

  signal p_reg    : pos_cnt_t;
  signal p_old_r  : pos_cnt_t;
  signal pos_r    : q16_t;
  signal v_prod_r : signed(63 downto 0);
  signal v_f_r    : q16_t;
  signal v_old_r  : q16_t;
  signal a_prod_r : signed(64 downto 0);
begin

  p_est : process (clk)
    variable v_delta   : pos_cnt_t;
    variable v_raw     : q16_t;
    variable v_acc_v_n : signed(C_ACC_V_W - 1 downto 0);
    variable v_f_var   : q16_t;
    variable v_dv      : signed(32 downto 0);
    variable a_raw     : q16_t;
    variable v_acc_a_n : signed(C_ACC_A_W - 1 downto 0);
    variable a_f_var   : q16_t;
  begin
    if rising_edge(clk) then
      if rst = '1' then
        state    <= ST_IDLE;
        first    <= '1';
        hist_p   <= (others => (others => '0'));
        hist_v   <= (others => C_Q16_ZERO);
        acc_v    <= (others => '0');
        acc_a    <= (others => '0');
        p_reg    <= (others => '0');
        p_old_r  <= (others => '0');
        pos_r    <= C_Q16_ZERO;
        v_prod_r <= (others => '0');
        v_f_r    <= C_Q16_ZERO;
        v_old_r  <= C_Q16_ZERO;
        a_prod_r <= (others => '0');
        pos      <= C_Q16_ZERO;
        vel      <= C_Q16_ZERO;
        acc      <= C_Q16_ZERO;
        valid    <= '0';
      else
        valid <= '0';

        case state is
          when ST_IDLE =>
            if ce = '1' then
              p_reg <= pos_cnt;
              if first = '1' then
                p_old_r <= pos_cnt;
                hist_p  <= (others => pos_cnt);
                first   <= '0';
              else
                p_old_r <= hist_p(G_VEL_WIN - 1);
                for i in G_VEL_WIN - 1 downto 1 loop
                  hist_p(i) <= hist_p(i - 1);
                end loop;
                hist_p(0) <= pos_cnt;
              end if;
              state <= ST_VEL_PROD;
            end if;

          when ST_VEL_PROD =>
            v_delta  := p_reg - p_old_r;
            v_prod_r <= v_delta * C_VEL_SCALE_S;
            pos_r    <= cnt_to_q16(p_reg);
            state    <= ST_VEL_IIR;

          when ST_VEL_IIR =>
            v_raw     := sat_q16(v_prod_r);
            v_acc_v_n := acc_v - shift_right(acc_v, G_VEL_SHIFT) + resize(v_raw, C_ACC_V_W);
            v_f_var   := resize(shift_right(v_acc_v_n, G_VEL_SHIFT), C_Q_WIDTH);
            acc_v     <= v_acc_v_n;
            v_f_r     <= v_f_var;
            v_old_r   <= hist_v(G_ACC_WIN - 1);
            for i in G_ACC_WIN - 1 downto 1 loop
              hist_v(i) <= hist_v(i - 1);
            end loop;
            hist_v(0) <= v_f_var;
            state     <= ST_ACC_PROD;

          when ST_ACC_PROD =>
            v_dv     := resize(v_f_r, 33) - resize(v_old_r, 33);
            a_prod_r <= v_dv * C_ACC_SCALE_S;
            state    <= ST_ACC_IIR;

          when ST_ACC_IIR =>
            a_raw     := sat_q16(a_prod_r);
            v_acc_a_n := acc_a - shift_right(acc_a, G_ACC_SHIFT) + resize(a_raw, C_ACC_A_W);
            a_f_var   := resize(shift_right(v_acc_a_n, G_ACC_SHIFT), C_Q_WIDTH);
            acc_a     <= v_acc_a_n;
            pos       <= pos_r;
            vel       <= v_f_r;
            acc       <= a_f_var;
            valid     <= '1';
            state     <= ST_IDLE;
        end case;
      end if;
    end if;
  end process p_est;

end architecture rtl;

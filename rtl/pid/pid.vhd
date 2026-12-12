library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use work.pme_pkg.all;

entity pid is
  generic (
    G_KI_SHIFT    : natural range 0 to 16 := 0;
    G_DFILT_SHIFT : natural range 0 to 8  := 0;
    G_OUT_MAX     : positive              := C_U_MAX;
    G_I_MAX       : positive              := C_I_MAX
  );
  port (
    clk   : in  std_logic;
    rst   : in  std_logic;
    en    : in  std_logic;
    clr   : in  std_logic;
    ref   : in  q16_t;
    meas  : in  q16_t;
    gains : in  pid_gains_t;
    u     : out q16_t;
    valid : out std_logic;
    sat   : out std_logic
  );
end entity pid;

architecture rtl of pid is

  constant C_U_R_W      : positive := C_PID_SUM_W - 32 + 1;  -- 51
  constant C_OUT_MAX_51 : signed(C_U_R_W - 1 downto 0) := to_signed(G_OUT_MAX, C_U_R_W);
  constant C_OUT_MIN_51 : signed(C_U_R_W - 1 downto 0) := -C_OUT_MAX_51;

  constant C_I_LIM_81   : signed(C_PID_I_W downto 0) :=
    shift_left(to_signed(G_I_MAX, C_PID_I_W + 1), 32);
  constant C_I_MIN_81   : signed(C_PID_I_W downto 0) := -C_I_LIM_81;

  -- Persistent PID state
  signal first    : std_logic := '1';
  signal y_prev   : q16_t := C_Q16_ZERO;
  signal d_f      : signed(C_PID_D_W - 1 downto 0) := (others => '0');
  signal i_acc    : signed(C_PID_I_W - 1 downto 0) := (others => '0');

  -- Pipeline stage 1 (latched at en)
  signal vld_s1   : std_logic := '0';
  signal e_s1     : q16_t := C_Q16_ZERO;
  signal dy_s1    : q16_t := C_Q16_ZERO;
  signal kp_s1    : q16_t := C_Q16_ZERO;
  signal ki_s1    : q16_t := C_Q16_ZERO;
  signal kd_s1    : q16_t := C_Q16_ZERO;

  -- Pipeline stage 2 (multipliers)
  signal vld_s2   : std_logic := '0';
  signal p_s2     : signed(63 downto 0) := (others => '0');
  signal d_raw_s2 : signed(C_PID_D_W - 1 downto 0) := (others => '0');
  signal inc_s2   : signed(C_PID_I_W - 1 downto 0) := (others => '0');

  -- Pipeline stage 3 (D filter)
  signal vld_s3   : std_logic := '0';
  signal p_s3     : signed(63 downto 0) := (others => '0');
  signal inc_s3   : signed(C_PID_I_W - 1 downto 0) := (others => '0');

begin

  p_pid : process(clk)
    variable v_d_diff  : signed(C_PID_D_W downto 0);
    variable v_u_pre   : signed(C_PID_SUM_W - 1 downto 0);
    variable v_u_r     : signed(C_U_R_W - 1 downto 0);
    variable v_hi      : boolean;
    variable v_lo      : boolean;
    variable v_inhibit : boolean;
    variable v_i_sum   : signed(C_PID_I_W downto 0);
  begin
    if rising_edge(clk) then
      if rst = '1' or clr = '1' then
        first    <= '1';
        y_prev   <= C_Q16_ZERO;
        d_f      <= (others => '0');
        i_acc    <= (others => '0');
        vld_s1   <= '0';
        e_s1     <= C_Q16_ZERO;
        dy_s1    <= C_Q16_ZERO;
        kp_s1    <= C_Q16_ZERO;
        ki_s1    <= C_Q16_ZERO;
        kd_s1    <= C_Q16_ZERO;
        vld_s2   <= '0';
        p_s2     <= (others => '0');
        d_raw_s2 <= (others => '0');
        inc_s2   <= (others => '0');
        vld_s3   <= '0';
        p_s3     <= (others => '0');
        inc_s3   <= (others => '0');
        u        <= C_Q16_ZERO;
        valid    <= '0';
        sat      <= '0';
      else
        vld_s1 <= '0';
        vld_s2 <= '0';
        vld_s3 <= '0';
        valid  <= '0';

        -- Stage 1: latch inputs, compute saturated error and derivative step
        if en = '1' then
          e_s1   <= q16_sub(ref, meas);
          if first = '1' then
            dy_s1 <= C_Q16_ZERO;
          else
            dy_s1 <= q16_sub(meas, y_prev);
          end if;
          y_prev <= meas;
          first  <= '0';
          kp_s1  <= gains.kp;
          ki_s1  <= gains.ki_ts;
          kd_s1  <= gains.kd_fs;
          vld_s1 <= '1';
        end if;

        -- Stage 2: P, D_raw, and I increment products
        if vld_s1 = '1' then
          p_s2     <= kp_s1 * e_s1;
          d_raw_s2 <= -resize(kd_s1 * dy_s1, C_PID_D_W);
          inc_s2   <= shift_left(resize(ki_s1 * e_s1, C_PID_I_W), 16 - G_KI_SHIFT);
          vld_s2   <= '1';
        end if;

        -- Stage 3: first-order IIR filter on D term
        if vld_s2 = '1' then
          if G_DFILT_SHIFT = 0 then
            d_f <= d_raw_s2;
          else
            v_d_diff := resize(d_raw_s2, C_PID_D_W + 1) - resize(d_f, C_PID_D_W + 1);
            d_f      <= d_f + resize(shift_right(v_d_diff, G_DFILT_SHIFT), C_PID_D_W);
          end if;
          p_s3   <= p_s2;
          inc_s3 <= inc_s2;
          vld_s3 <= '1';
        end if;

        -- Stage 4: sum, round, saturate output, conditional integrator update
        if vld_s3 = '1' then
          v_u_pre := shift_left(resize(p_s3, C_PID_SUM_W), 16)
                   + resize(i_acc, C_PID_SUM_W)
                   + shift_left(resize(d_f, C_PID_SUM_W), 16);
          v_u_r := round_shift(v_u_pre, 32);

          v_hi := (v_u_r > C_OUT_MAX_51);
          v_lo := (v_u_r < C_OUT_MIN_51);

          u <= clamp_q16(v_u_r, G_OUT_MAX);
          if v_hi or v_lo then
            sat <= '1';
          else
            sat <= '0';
          end if;

          v_inhibit := (v_hi and (inc_s3 > 0)) or (v_lo and (inc_s3 < 0));
          if not v_inhibit then
            v_i_sum := resize(i_acc, C_PID_I_W + 1) + resize(inc_s3, C_PID_I_W + 1);
            if v_i_sum > C_I_LIM_81 then
              i_acc <= resize(C_I_LIM_81, C_PID_I_W);
            elsif v_i_sum < C_I_MIN_81 then
              i_acc <= resize(C_I_MIN_81, C_PID_I_W);
            else
              i_acc <= resize(v_i_sum, C_PID_I_W);
            end if;
          end if;

          valid <= '1';
        end if;
      end if;
    end if;
  end process p_pid;

end architecture rtl;

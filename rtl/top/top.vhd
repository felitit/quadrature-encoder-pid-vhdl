library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use work.pme_pkg.all;

entity top is
  generic (
    G_CTRL_DIV : positive := C_CTRL_DIV;
    G_FILT_LEN : positive := C_ENC_FILT_LEN
  );
  port (
    clk        : in  std_logic;
    rst        : in  std_logic;
    enc_a      : in  std_logic;
    enc_b      : in  std_logic;
    mode       : in  mode_t;
    pos_ref    : in  q16_t;
    vel_ref    : in  q16_t;
    acc_ref    : in  q16_t;
    gains_pos  : in  pid_gains_t := C_GAINS_POS;
    gains_vel  : in  pid_gains_t := C_GAINS_VEL;
    gains_acc  : in  pid_gains_t := C_GAINS_ACC;
    u_cmd      : out q16_t;
    u_valid    : out std_logic;
    ce_ctrl    : out std_logic;
    mode_act   : out mode_t;
    pos_cnt    : out pos_cnt_t;
    pos_meas   : out q16_t;
    vel_meas   : out q16_t;
    acc_meas   : out q16_t;
    meas_valid : out std_logic;
    u_pos      : out q16_t;
    u_vel      : out q16_t;
    u_acc      : out q16_t;
    pid_sat    : out std_logic_vector(2 downto 0);
    enc_err    : out std_logic;
    all_on     : in  std_logic := '0';
    all_act    : out std_logic
  );
end entity top;

architecture rtl of top is

  -- Control rate divider, mode synchronizer, and all_on synchronizer
  signal ctr          : natural range 0 to G_CTRL_DIV - 1 := 0;
  signal ce_ctrl_r    : std_logic := '0';
  signal mode_s1      : mode_t    := C_MODE_OFF;
  signal mode_s2      : mode_t    := C_MODE_OFF;
  signal mode_act_r   : mode_t    := C_MODE_OFF;
  signal all_s1       : std_logic := '0';
  signal all_s2       : std_logic := '0';
  signal all_act_r    : std_logic := '0';
  signal all_chg_clr  : std_logic := '0';

  -- Active-mode PID clear signals (unselected PIDs held in clr)
  signal mode_active  : boolean;
  signal all_running  : boolean;
  signal clr_pos      : std_logic;
  signal clr_vel      : std_logic;
  signal clr_acc      : std_logic;

  -- Internal datapath interconnects
  signal pos_cnt_s    : pos_cnt_t := (others => '0');
  signal enc_err_s    : std_logic := '0';
  signal pos_meas_s   : q16_t     := C_Q16_ZERO;
  signal vel_meas_s   : q16_t     := C_Q16_ZERO;
  signal acc_meas_s   : q16_t     := C_Q16_ZERO;
  signal meas_valid_s : std_logic := '0';

  signal u_pos_s      : q16_t     := C_Q16_ZERO;
  signal u_vel_s      : q16_t     := C_Q16_ZERO;
  signal u_acc_s      : q16_t     := C_Q16_ZERO;
  signal valid_pos_s  : std_logic := '0';
  signal valid_vel_s  : std_logic := '0';
  signal valid_acc_s  : std_logic := '0';
  signal sat_pos_s    : std_logic := '0';
  signal sat_vel_s    : std_logic := '0';
  signal sat_acc_s    : std_logic := '0';

  -- Registered command output
  signal u_cmd_r      : q16_t     := C_Q16_ZERO;
  signal u_valid_r    : std_logic := '0';

begin

  -- Quadrature decoder (2-FF sync + glitch filter inside)
  i_enc : entity work.encoder
    generic map (
      G_FILT_LEN => G_FILT_LEN
    )
    port map (
      clk     => clk,
      rst     => rst,
      a_in    => enc_a,
      b_in    => enc_b,
      pos_cnt => pos_cnt_s,
      err     => enc_err_s
    );

  -- Position / velocity / acceleration estimator
  i_est : entity work.estimator
    generic map (
      G_VEL_WIN   => C_VEL_WIN,
      G_VEL_SCALE => C_VEL_SCALE,
      G_VEL_SHIFT => C_VEL_SHIFT,
      G_ACC_WIN   => C_ACC_WIN,
      G_ACC_SCALE => C_ACC_SCALE,
      G_ACC_SHIFT => C_ACC_SHIFT
    )
    port map (
      clk     => clk,
      rst     => rst,
      ce      => ce_ctrl_r,
      pos_cnt => pos_cnt_s,
      pos     => pos_meas_s,
      vel     => vel_meas_s,
      acc     => acc_meas_s,
      valid   => meas_valid_s
    );

  -- Combined mode active when all_act='1' and mode_act is a valid active mode
  mode_active <= (mode_act_r = C_MODE_POS) or
                 (mode_act_r = C_MODE_VEL) or
                 (mode_act_r = C_MODE_ACC);
  all_running <= (all_act_r = '1') and mode_active;

  -- Only active PID(s) run; unselected PIDs and all_act transitions get clr
  clr_pos <= '0' when (all_chg_clr = '0') and (all_running or (mode_act_r = C_MODE_POS)) else '1';
  clr_vel <= '0' when (all_chg_clr = '0') and (all_running or (mode_act_r = C_MODE_VEL)) else '1';
  clr_acc <= '0' when (all_chg_clr = '0') and (all_running or (mode_act_r = C_MODE_ACC)) else '1';

  -- Position PID
  i_pid_pos : entity work.pid
    generic map (
      G_KI_SHIFT    => C_POS_KI_SHIFT,
      G_DFILT_SHIFT => C_POS_DFILT_SHIFT,
      G_OUT_MAX     => C_U_MAX,
      G_I_MAX       => C_I_MAX
    )
    port map (
      clk   => clk,
      rst   => rst,
      en    => meas_valid_s,
      clr   => clr_pos,
      ref   => pos_ref,
      meas  => pos_meas_s,
      gains => gains_pos,
      u     => u_pos_s,
      valid => valid_pos_s,
      sat   => sat_pos_s
    );

  -- Velocity PID
  i_pid_vel : entity work.pid
    generic map (
      G_KI_SHIFT    => C_VEL_KI_SHIFT,
      G_DFILT_SHIFT => C_VEL_DFILT_SHIFT,
      G_OUT_MAX     => C_U_MAX,
      G_I_MAX       => C_I_MAX
    )
    port map (
      clk   => clk,
      rst   => rst,
      en    => meas_valid_s,
      clr   => clr_vel,
      ref   => vel_ref,
      meas  => vel_meas_s,
      gains => gains_vel,
      u     => u_vel_s,
      valid => valid_vel_s,
      sat   => sat_vel_s
    );

  -- Acceleration PID
  i_pid_acc : entity work.pid
    generic map (
      G_KI_SHIFT    => C_ACC_KI_SHIFT,
      G_DFILT_SHIFT => C_ACC_DFILT_SHIFT,
      G_OUT_MAX     => C_U_MAX,
      G_I_MAX       => C_I_MAX
    )
    port map (
      clk   => clk,
      rst   => rst,
      en    => meas_valid_s,
      clr   => clr_acc,
      ref   => acc_ref,
      meas  => acc_meas_s,
      gains => gains_acc,
      u     => u_acc_s,
      valid => valid_acc_s,
      sat   => sat_acc_s
    );

  -- Control strobe, 2-FF mode/all_on synchronizers, latches, and u_cmd mux/sum
  p_ctrl : process (clk) is
    variable v_all_next : std_logic;
    variable v_u_sum    : signed(33 downto 0);
  begin
    if rising_edge(clk) then
      if rst = '1' then
        ctr         <= 0;
        ce_ctrl_r   <= '0';
        mode_s1     <= C_MODE_OFF;
        mode_s2     <= C_MODE_OFF;
        mode_act_r  <= C_MODE_OFF;
        all_s1      <= '0';
        all_s2      <= '0';
        all_act_r   <= '0';
        all_chg_clr <= '0';
        u_cmd_r     <= C_Q16_ZERO;
        u_valid_r   <= '0';
      else
        if ctr = G_CTRL_DIV - 1 then
          ctr       <= 0;
          ce_ctrl_r <= '1';
        else
          ctr       <= ctr + 1;
          ce_ctrl_r <= '0';
        end if;

        mode_s1     <= mode;
        mode_s2     <= mode_s1;
        all_s1      <= all_on;
        all_s2      <= all_s1;
        all_chg_clr <= '0';

        if ce_ctrl_r = '1' then
          mode_act_r <= mode_s2;
          if all_s2 = '1' then
            v_all_next := '1';
          else
            v_all_next := '0';
          end if;
          all_act_r <= v_all_next;
          if v_all_next /= all_act_r then
            all_chg_clr <= '1';
          end if;
        end if;

        if all_running then
          v_u_sum   := resize(u_pos_s, 34) + resize(u_vel_s, 34) + resize(u_acc_s, 34);
          u_cmd_r   <= clamp_q16(v_u_sum, C_U_MAX);
          u_valid_r <= valid_pos_s and valid_vel_s and valid_acc_s;
        else
          case mode_act_r is
            when C_MODE_POS =>
              u_cmd_r   <= u_pos_s;
              u_valid_r <= valid_pos_s;
            when C_MODE_VEL =>
              u_cmd_r   <= u_vel_s;
              u_valid_r <= valid_vel_s;
            when C_MODE_ACC =>
              u_cmd_r   <= u_acc_s;
              u_valid_r <= valid_acc_s;
            when others =>
              u_cmd_r   <= C_Q16_ZERO;
              u_valid_r <= '0';
          end case;
        end if;
      end if;
    end if;
  end process p_ctrl;

  -- Output port assignments
  u_cmd      <= u_cmd_r;
  u_valid    <= u_valid_r;
  ce_ctrl    <= ce_ctrl_r;
  mode_act   <= mode_act_r;
  pos_cnt    <= pos_cnt_s;
  pos_meas   <= pos_meas_s;
  vel_meas   <= vel_meas_s;
  acc_meas   <= acc_meas_s;
  meas_valid <= meas_valid_s;
  u_pos      <= u_pos_s;
  u_vel      <= u_vel_s;
  u_acc      <= u_acc_s;
  pid_sat    <= sat_acc_s & sat_vel_s & sat_pos_s;
  enc_err    <= enc_err_s;
  all_act    <= all_act_r;

end architecture rtl;

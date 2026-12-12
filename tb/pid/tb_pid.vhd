library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use work.pme_pkg.all;

entity tb_pid is
end entity tb_pid;

architecture sim of tb_pid is

  constant C_CLK_PERIOD : time := 20 ns;
  constant C_EN_PERIOD  : positive := 20;

  signal clk : std_logic := '0';
  signal rst : std_logic := '1';

  -- DUT 1: default generics (S=0, F=0, OUT_MAX=I_MAX=65536)
  signal en_def    : std_logic := '0';
  signal clr_def   : std_logic := '0';
  signal ref_def   : q16_t := C_Q16_ZERO;
  signal meas_def  : q16_t := C_Q16_ZERO;
  signal gains_def : pid_gains_t := C_GAINS_ZERO;
  signal u_def     : q16_t;
  signal valid_def : std_logic;
  signal sat_def   : std_logic;

  -- DUT 2: G_KI_SHIFT = 4
  signal en_ki4    : std_logic := '0';
  signal clr_ki4   : std_logic := '0';
  signal ref_ki4   : q16_t := C_Q16_ZERO;
  signal meas_ki4  : q16_t := C_Q16_ZERO;
  signal gains_ki4 : pid_gains_t := C_GAINS_ZERO;
  signal u_ki4     : q16_t;
  signal valid_ki4 : std_logic;
  signal sat_ki4   : std_logic;

  -- DUT 3: G_DFILT_SHIFT = 2
  signal en_df2    : std_logic := '0';
  signal clr_df2   : std_logic := '0';
  signal ref_df2   : q16_t := C_Q16_ZERO;
  signal meas_df2  : q16_t := C_Q16_ZERO;
  signal gains_df2 : pid_gains_t := C_GAINS_ZERO;
  signal u_df2     : q16_t;
  signal valid_df2 : std_logic;
  signal sat_df2   : std_logic;

begin

  clk <= not clk after C_CLK_PERIOD / 2;

  i_dut_def : entity work.pid
    generic map (
      G_KI_SHIFT    => 0,
      G_DFILT_SHIFT => 0,
      G_OUT_MAX     => C_U_MAX,
      G_I_MAX       => C_I_MAX
    )
    port map (
      clk   => clk,
      rst   => rst,
      en    => en_def,
      clr   => clr_def,
      ref   => ref_def,
      meas  => meas_def,
      gains => gains_def,
      u     => u_def,
      valid => valid_def,
      sat   => sat_def
    );

  i_dut_ki4 : entity work.pid
    generic map (
      G_KI_SHIFT    => 4,
      G_DFILT_SHIFT => 0,
      G_OUT_MAX     => C_U_MAX,
      G_I_MAX       => C_I_MAX
    )
    port map (
      clk   => clk,
      rst   => rst,
      en    => en_ki4,
      clr   => clr_ki4,
      ref   => ref_ki4,
      meas  => meas_ki4,
      gains => gains_ki4,
      u     => u_ki4,
      valid => valid_ki4,
      sat   => sat_ki4
    );

  i_dut_df2 : entity work.pid
    generic map (
      G_KI_SHIFT    => 0,
      G_DFILT_SHIFT => 2,
      G_OUT_MAX     => C_U_MAX,
      G_I_MAX       => C_I_MAX
    )
    port map (
      clk   => clk,
      rst   => rst,
      en    => en_df2,
      clr   => clr_df2,
      ref   => ref_df2,
      meas  => meas_df2,
      gains => gains_df2,
      u     => u_df2,
      valid => valid_df2,
      sat   => sat_df2
    );

  p_test : process

    function mk_gains(kp_i, ki_i, kd_i : integer) return pid_gains_t is
      variable v_g : pid_gains_t;
    begin
      v_g.kp    := to_signed(kp_i, C_Q_WIDTH);
      v_g.ki_ts := to_signed(ki_i, C_Q_WIDTH);
      v_g.kd_fs := to_signed(kd_i, C_Q_WIDTH);
      return v_g;
    end function mk_gains;

    procedure chk_res(
      got_u   : q16_t;
      got_sat : std_logic;
      exp_u   : integer;
      exp_sat : std_logic;
      tag     : string
    ) is
    begin
      assert to_integer(got_u) = exp_u
        report tag & " u mismatch: got=" & integer'image(to_integer(got_u)) &
               " exp=" & integer'image(exp_u)
        severity failure;
      assert got_sat = exp_sat
        report tag & " sat mismatch: got=" & std_logic'image(got_sat) &
               " exp=" & std_logic'image(exp_sat)
        severity failure;
    end procedure chk_res;

    procedure chk_u(
      got_u : q16_t;
      exp_u : integer;
      tag   : string
    ) is
    begin
      assert to_integer(got_u) = exp_u
        report tag & " u mismatch: got=" & integer'image(to_integer(got_u)) &
               " exp=" & integer'image(exp_u)
        severity failure;
    end procedure chk_u;

    procedure clear_def(tag : string) is
    begin
      wait until falling_edge(clk);
      clr_def <= '1';
      en_def  <= '0';
      wait until rising_edge(clk);
      wait until falling_edge(clk);
      clr_def <= '0';
      assert u_def = C_Q16_ZERO and sat_def = '0' and valid_def = '0'
        report tag & ": clr did not zero outputs"
        severity failure;
    end procedure clear_def;

    procedure clear_ki4(tag : string) is
    begin
      wait until falling_edge(clk);
      clr_ki4 <= '1';
      en_ki4  <= '0';
      wait until rising_edge(clk);
      wait until falling_edge(clk);
      clr_ki4 <= '0';
      assert u_ki4 = C_Q16_ZERO and sat_ki4 = '0' and valid_ki4 = '0'
        report tag & ": clr_ki4 did not zero outputs"
        severity failure;
    end procedure clear_ki4;

    procedure clear_df2(tag : string) is
    begin
      wait until falling_edge(clk);
      clr_df2 <= '1';
      en_df2  <= '0';
      wait until rising_edge(clk);
      wait until falling_edge(clk);
      clr_df2 <= '0';
      assert u_df2 = C_Q16_ZERO and sat_df2 = '0' and valid_df2 = '0'
        report tag & ": clr_df2 did not zero outputs"
        severity failure;
    end procedure clear_df2;

    procedure step_def(
      r_val   : q16_t;
      y_val   : q16_t;
      g_val   : pid_gains_t;
      out_u   : out q16_t;
      out_sat : out std_logic;
      tag     : string
    ) is
      variable v_prev_u   : q16_t;
      variable v_prev_sat : std_logic;
      variable v_vld_cnt  : natural := 0;
      variable v_lat      : natural := 0;
    begin
      wait until falling_edge(clk);
      v_prev_u   := u_def;
      v_prev_sat := sat_def;
      ref_def    <= r_val;
      meas_def   <= y_val;
      gains_def  <= g_val;
      en_def     <= '1';

      -- Rising edge 0: en is sampled
      wait until rising_edge(clk);
      wait until falling_edge(clk);
      en_def <= '0';
      assert valid_def = '0'
        report tag & " (P12): combinational/0-clk valid detected"
        severity failure;
      assert u_def = v_prev_u and sat_def = v_prev_sat
        report tag & " (P12): output changed without valid"
        severity failure;

      for cyc in 1 to C_EN_PERIOD - 1 loop
        wait until rising_edge(clk);
        wait until falling_edge(clk);
        if valid_def = '1' then
          v_vld_cnt := v_vld_cnt + 1;
          v_lat     := cyc;
          out_u     := u_def;
          out_sat   := sat_def;
          v_prev_u  := u_def;
          v_prev_sat := sat_def;
        else
          assert u_def = v_prev_u and sat_def = v_prev_sat
            report tag & " (P12): output changed while valid=0"
            severity failure;
        end if;
      end loop;

      assert v_vld_cnt = 1
        report tag & " (P12): expected 1 valid pulse per en, got " &
               integer'image(v_vld_cnt)
        severity failure;
      assert v_lat >= 1 and v_lat <= C_PID_LAT_MAX
        report tag & " (P12): latency out of range 1..8: " &
               integer'image(v_lat)
        severity failure;
    end procedure step_def;

    procedure step_ki4(
      r_val   : q16_t;
      y_val   : q16_t;
      g_val   : pid_gains_t;
      out_u   : out q16_t;
      out_sat : out std_logic;
      tag     : string
    ) is
      variable v_prev_u   : q16_t;
      variable v_prev_sat : std_logic;
      variable v_vld_cnt  : natural := 0;
      variable v_lat      : natural := 0;
    begin
      wait until falling_edge(clk);
      v_prev_u   := u_ki4;
      v_prev_sat := sat_ki4;
      ref_ki4    <= r_val;
      meas_ki4   <= y_val;
      gains_ki4  <= g_val;
      en_ki4     <= '1';

      wait until rising_edge(clk);
      wait until falling_edge(clk);
      en_ki4 <= '0';
      assert valid_ki4 = '0'
        report tag & " (P12): ki4 0-clk valid detected"
        severity failure;

      for cyc in 1 to C_EN_PERIOD - 1 loop
        wait until rising_edge(clk);
        wait until falling_edge(clk);
        if valid_ki4 = '1' then
          v_vld_cnt := v_vld_cnt + 1;
          v_lat     := cyc;
          out_u     := u_ki4;
          out_sat   := sat_ki4;
          v_prev_u  := u_ki4;
          v_prev_sat := sat_ki4;
        else
          assert u_ki4 = v_prev_u and sat_ki4 = v_prev_sat
            report tag & " (P12): ki4 output changed while valid=0"
            severity failure;
        end if;
      end loop;

      assert v_vld_cnt = 1
        report tag & " (P12): ki4 expected 1 valid pulse, got " &
               integer'image(v_vld_cnt)
        severity failure;
      assert v_lat >= 1 and v_lat <= C_PID_LAT_MAX
        report tag & " (P12): ki4 latency out of range: " &
               integer'image(v_lat)
        severity failure;
    end procedure step_ki4;

    procedure step_df2(
      r_val   : q16_t;
      y_val   : q16_t;
      g_val   : pid_gains_t;
      out_u   : out q16_t;
      out_sat : out std_logic;
      tag     : string
    ) is
      variable v_prev_u   : q16_t;
      variable v_prev_sat : std_logic;
      variable v_vld_cnt  : natural := 0;
      variable v_lat      : natural := 0;
    begin
      wait until falling_edge(clk);
      v_prev_u   := u_df2;
      v_prev_sat := sat_df2;
      ref_df2    <= r_val;
      meas_df2   <= y_val;
      gains_df2  <= g_val;
      en_df2     <= '1';

      wait until rising_edge(clk);
      wait until falling_edge(clk);
      en_df2 <= '0';
      assert valid_df2 = '0'
        report tag & " (P12): df2 0-clk valid detected"
        severity failure;

      for cyc in 1 to C_EN_PERIOD - 1 loop
        wait until rising_edge(clk);
        wait until falling_edge(clk);
        if valid_df2 = '1' then
          v_vld_cnt := v_vld_cnt + 1;
          v_lat     := cyc;
          out_u     := u_df2;
          out_sat   := sat_df2;
          v_prev_u  := u_df2;
          v_prev_sat := sat_df2;
        else
          assert u_df2 = v_prev_u and sat_df2 = v_prev_sat
            report tag & " (P12): df2 output changed while valid=0"
            severity failure;
        end if;
      end loop;

      assert v_vld_cnt = 1
        report tag & " (P12): df2 expected 1 valid pulse, got " &
               integer'image(v_vld_cnt)
        severity failure;
      assert v_lat >= 1 and v_lat <= C_PID_LAT_MAX
        report tag & " (P12): df2 latency out of range: " &
               integer'image(v_lat)
        severity failure;
    end procedure step_df2;

    variable v_u   : q16_t;
    variable v_sat : std_logic;
    variable v_g   : pid_gains_t;

  begin
    -- Synchronous reset
    rst <= '1';
    for i in 1 to 5 loop
      wait until rising_edge(clk);
    end loop;
    wait until falling_edge(clk);
    assert u_def = C_Q16_ZERO and sat_def = '0' and valid_def = '0'
      report "Reset check failed on dut_def" severity failure;
    assert u_ki4 = C_Q16_ZERO and sat_ki4 = '0' and valid_ki4 = '0'
      report "Reset check failed on dut_ki4" severity failure;
    assert u_df2 = C_Q16_ZERO and sat_df2 = '0' and valid_df2 = '0'
      report "Reset check failed on dut_df2" severity failure;
    rst <= '0';

    -------------------------------------------------------------------------
    -- P1: P only (kp=0.5=32768, r=1.0=65536, y=0.25=16384 -> u=24576, sat=0)
    -------------------------------------------------------------------------
    clear_def("P1");
    v_g := mk_gains(32768, 0, 0);
    step_def(to_signed(65536, 32), to_signed(16384, 32), v_g, v_u, v_sat, "P1");
    chk_res(v_u, v_sat, 24576, '0', "P1");

    -------------------------------------------------------------------------
    -- P2: P saturation (kp=1.5=98304, r=1.0, y=0.25 -> u=65536, sat=1)
    -------------------------------------------------------------------------
    clear_def("P2");
    v_g := mk_gains(98304, 0, 0);
    step_def(to_signed(65536, 32), to_signed(16384, 32), v_g, v_u, v_sat, "P2");
    chk_res(v_u, v_sat, 65536, '1', "P2");

    -------------------------------------------------------------------------
    -- P3: Rounding (kp=1 raw, e=+0x8000 / -0x8000 -> u=1 / 0)
    -------------------------------------------------------------------------
    clear_def("P3");
    v_g := mk_gains(1, 0, 0);
    step_def(to_signed(32768, 32), C_Q16_ZERO, v_g, v_u, v_sat, "P3(+0.5)");
    chk_res(v_u, v_sat, 1, '0', "P3(+0.5)");

    step_def(to_signed(-32768, 32), C_Q16_ZERO, v_g, v_u, v_sat, "P3(-0.5)");
    chk_res(v_u, v_sat, 0, '0', "P3(-0.5)");

    -------------------------------------------------------------------------
    -- P4: No deadzone (kp=0, ki_ts=1, e=1 raw -> k=32767: u=0, k=32768: u=1)
    -------------------------------------------------------------------------
    clear_def("P4");
    v_g := mk_gains(0, 1, 0);
    for k in 0 to 32768 loop
      step_def(to_signed(1, 32), C_Q16_ZERO, v_g, v_u, v_sat, "P4");
      if k < 32768 then
        chk_res(v_u, v_sat, 0, '0', "P4(k=" & integer'image(k) & ")");
      else
        chk_res(v_u, v_sat, 1, '0', "P4(k=32768)");
      end if;
    end loop;

    -------------------------------------------------------------------------
    -- P5: I ramp & clamp (kp=0, ki_ts=655, e=1.0 -> u[k]=655*k k=0..100,
    --     k>=101 u=65536; then e->-1.0: first u=65536, next u=64881)
    -------------------------------------------------------------------------
    clear_def("P5");
    v_g := mk_gains(0, 655, 0);
    for k in 0 to 105 loop
      step_def(to_signed(65536, 32), C_Q16_ZERO, v_g, v_u, v_sat, "P5");
      if k <= 100 then
        chk_res(v_u, v_sat, 655 * k, '0', "P5(k=" & integer'image(k) & ")");
      else
        chk_u(v_u, 65536, "P5(k=" & integer'image(k) & ")");
      end if;
    end loop;
    step_def(to_signed(-65536, 32), C_Q16_ZERO, v_g, v_u, v_sat, "P5(rev1)");
    chk_u(v_u, 65536, "P5(rev1)");
    step_def(to_signed(-65536, 32), C_Q16_ZERO, v_g, v_u, v_sat, "P5(rev2)");
    chk_res(v_u, v_sat, 64881, '0', "P5(rev2)");

    -------------------------------------------------------------------------
    -- P6: G_KI_SHIFT=4, ki_ts=655, e=1.0 -> u[8]=328, u[16]=655, u[32]=1310
    -------------------------------------------------------------------------
    clear_ki4("P6");
    v_g := mk_gains(0, 655, 0);
    for k in 0 to 32 loop
      step_ki4(to_signed(65536, 32), C_Q16_ZERO, v_g, v_u, v_sat, "P6");
      if k = 0 then
        chk_res(v_u, v_sat, 0, '0', "P6(k=0)");
      elsif k = 8 then
        chk_res(v_u, v_sat, 328, '0', "P6(k=8)");
      elsif k = 16 then
        chk_res(v_u, v_sat, 655, '0', "P6(k=16)");
      elsif k = 32 then
        chk_res(v_u, v_sat, 1310, '0', "P6(k=32)");
      end if;
    end loop;

    -------------------------------------------------------------------------
    -- P7: Anti-windup (kp=0.5, ki_ts=6554, r=2.0, y=0 for 50 samples,
    --     then r=y=0 -> phase 1 u=65536, phase 2 first u=13108)
    -------------------------------------------------------------------------
    clear_def("P7");
    v_g := mk_gains(32768, 6554, 0);
    for k in 0 to 49 loop
      step_def(to_signed(131072, 32), C_Q16_ZERO, v_g, v_u, v_sat, "P7(ph1)");
      chk_u(v_u, 65536, "P7(ph1,k=" & integer'image(k) & ")");
      if k = 0 then
        assert v_sat = '0' report "P7(ph1,k=0): expected sat=0" severity failure;
      else
        assert v_sat = '1' report "P7(ph1,k>0): expected sat=1" severity failure;
      end if;
    end loop;
    step_def(C_Q16_ZERO, C_Q16_ZERO, v_g, v_u, v_sat, "P7(ph2)");
    chk_res(v_u, v_sat, 13108, '0', "P7(ph2)");

    -------------------------------------------------------------------------
    -- P8: Derivative on measurement (kd_fs=10.0=655360, kp=ki=0;
    --     after clr: y=0.5 -> 0; y=0.5 (with r step) -> 0; y=0.5+3277 -> -32770)
    -------------------------------------------------------------------------
    clear_def("P8");
    v_g := mk_gains(0, 0, 655360);
    step_def(C_Q16_ZERO, to_signed(32768, 32), v_g, v_u, v_sat, "P8(s0)");
    chk_res(v_u, v_sat, 0, '0', "P8(s0)");

    -- Step on r (0 -> 1.0) while y stays 0.5: u must stay 0
    step_def(to_signed(65536, 32), to_signed(32768, 32), v_g, v_u, v_sat, "P8(s1_rstep)");
    chk_res(v_u, v_sat, 0, '0', "P8(s1_rstep)");

    -- Step on y (+3277 raw)
    step_def(to_signed(65536, 32), to_signed(32768 + 3277, 32), v_g, v_u, v_sat, "P8(s2_ystep)");
    chk_res(v_u, v_sat, -32770, '0', "P8(s2_ystep)");

    -- Another step on r while y stays constant
    step_def(to_signed(-65536, 32), to_signed(32768 + 3277, 32), v_g, v_u, v_sat, "P8(s3_rstep)");
    chk_res(v_u, v_sat, 0, '0', "P8(s3_rstep)");

    -------------------------------------------------------------------------
    -- P9: D filter G_DFILT_SHIFT=2, P8's last step -> first sample u = -8192
    -------------------------------------------------------------------------
    clear_df2("P9");
    v_g := mk_gains(0, 0, 655360);
    step_df2(C_Q16_ZERO, to_signed(32768, 32), v_g, v_u, v_sat, "P9(s0)");
    chk_res(v_u, v_sat, 0, '0', "P9(s0)");
    step_df2(C_Q16_ZERO, to_signed(32768, 32), v_g, v_u, v_sat, "P9(s1)");
    chk_res(v_u, v_sat, 0, '0', "P9(s1)");
    step_df2(C_Q16_ZERO, to_signed(32768 + 3277, 32), v_g, v_u, v_sat, "P9(s2)");
    chk_res(v_u, v_sat, -8192, '0', "P9(s2)");

    -------------------------------------------------------------------------
    -- P10: Error overflow (r=+32767.0, y=-32767.0, kp=1.0 -> u=+65536, sat=1)
    -------------------------------------------------------------------------
    clear_def("P10");
    v_g := mk_gains(65536, 0, 0);
    step_def(q16_from_int(32767), q16_from_int(-32767), v_g, v_u, v_sat, "P10(pos)");
    chk_res(v_u, v_sat, 65536, '1', "P10(pos)");
    step_def(q16_from_int(-32767), q16_from_int(32767), v_g, v_u, v_sat, "P10(neg)");
    chk_res(v_u, v_sat, -65536, '1', "P10(neg)");

    -------------------------------------------------------------------------
    -- P11: clr (u=0, sat=0 next clk; clr=1 & en=1 -> no valid; I & first reset)
    -------------------------------------------------------------------------
    clear_def("P11");
    -- Charge integrator without output saturation (kp=0, ki_ts=65536, e=0.5)
    v_g := mk_gains(0, 65536, 0);
    step_def(to_signed(32768, 32), C_Q16_ZERO, v_g, v_u, v_sat, "P11(charge0)");
    chk_res(v_u, v_sat, 0, '0', "P11(charge0)");
    step_def(to_signed(32768, 32), C_Q16_ZERO, v_g, v_u, v_sat, "P11(charge1)");
    chk_res(v_u, v_sat, 32768, '0', "P11(charge1)");
    step_def(to_signed(32768, 32), C_Q16_ZERO, v_g, v_u, v_sat, "P11(charge2)");
    assert to_integer(v_u) > 0 and v_sat = '0'
      report "P11(charge2): expected u>0 and sat=0 before clr"
      severity failure;
    chk_res(v_u, v_sat, 65536, '0', "P11(charge2)");

    -- Drive sat=1 as well while keeping charged integrator (P+I = 2.0 > 1.0)
    v_g := mk_gains(65536, 0, 0);
    step_def(to_signed(65536, 32), C_Q16_ZERO, v_g, v_u, v_sat, "P11(sat_before_clr)");
    chk_res(v_u, v_sat, 65536, '1', "P11(sat_before_clr)");

    -- Assert clr=1 and en=1 on the same rising edge
    wait until falling_edge(clk);
    clr_def   <= '1';
    en_def    <= '1';
    ref_def   <= to_signed(65536, 32);
    meas_def  <= C_Q16_ZERO;
    gains_def <= v_g;

    wait until rising_edge(clk);
    wait until falling_edge(clk);
    assert u_def = C_Q16_ZERO and sat_def = '0' and valid_def = '0'
      report "P11: u/sat/valid not 0 on clk immediately after clr=1"
      severity failure;

    en_def  <= '0';
    clr_def <= '0';

    -- Ensure ignored en produces no valid pulse
    for cyc in 1 to C_EN_PERIOD - 1 loop
      wait until rising_edge(clk);
      wait until falling_edge(clk);
      assert valid_def = '0' and u_def = C_Q16_ZERO and sat_def = '0'
        report "P11: spurious valid or non-zero output after clr=1 & en=1"
        severity failure;
    end loop;

    -- Confirm integrator was cleared (kp=0, ki_ts=0, e=0 -> u=0)
    step_def(C_Q16_ZERO, C_Q16_ZERO, C_GAINS_ZERO, v_u, v_sat, "P11(I_cleared)");
    chk_res(v_u, v_sat, 0, '0', "P11(I_cleared)");

    -- Verify clr aborts in-flight calculations (1, 2, and 3 clks after en)
    -- and resets 'first'/'y_prev' (aborted sample uses y=0.25, post-clr uses y=0.5)
    for delay_cyc in 1 to 3 loop
      wait until falling_edge(clk);
      en_def    <= '1';
      ref_def   <= to_signed(65536, 32);
      meas_def  <= to_signed(16384, 32); -- 0.25 (distinct from post-clr 0.5)
      gains_def <= mk_gains(65536, 0, 655360);
      wait until rising_edge(clk);
      wait until falling_edge(clk);
      en_def <= '0';

      for w in 2 to delay_cyc loop
        assert valid_def = '0'
          report "P11(abort_d" & integer'image(delay_cyc) & "): unexpected early valid"
          severity failure;
        wait until rising_edge(clk);
        wait until falling_edge(clk);
      end loop;

      clr_def <= '1';
      wait until rising_edge(clk);
      wait until falling_edge(clk);
      clr_def <= '0';
      assert u_def = C_Q16_ZERO and sat_def = '0' and valid_def = '0'
        report "P11(abort_d" & integer'image(delay_cyc) & "): mid-flight clr did not clear outputs"
        severity failure;

      for cyc in 1 to C_EN_PERIOD - 1 loop
        wait until rising_edge(clk);
        wait until falling_edge(clk);
        assert valid_def = '0' and u_def = C_Q16_ZERO and sat_def = '0'
          report "P11(abort_d" & integer'image(delay_cyc) & "): aborted op produced valid"
          severity failure;
      end loop;

      -- After clr, first sample uses y=0.5 (32768) with kd_fs=10.0:
      -- stale y_prev=0.25 would yield u=-65536; reset first='1' yields dy=0 -> u=0
      step_def(C_Q16_ZERO, to_signed(32768, 32), mk_gains(0, 0, 655360), v_u, v_sat,
               "P11(first_reset_d" & integer'image(delay_cyc) & ")");
      chk_res(v_u, v_sat, 0, '0',
              "P11(first_reset_d" & integer'image(delay_cyc) & ")");
    end loop;

    -------------------------------------------------------------------------
    -- P12: Explicit handshake sweep across all three generic configurations
    -------------------------------------------------------------------------
    clear_def("P12");
    clear_ki4("P12");
    clear_df2("P12");
    for k in 0 to 4 loop
      step_def(to_signed((k + 1) * 8192, 32), to_signed(k * 4096, 32),
               mk_gains(32768, 256, 16384), v_u, v_sat, "P12(def)");
      step_ki4(to_signed((k + 1) * 8192, 32), to_signed(k * 4096, 32),
               mk_gains(32768, 256, 16384), v_u, v_sat, "P12(ki4)");
      step_df2(to_signed((k + 1) * 8192, 32), to_signed(k * 4096, 32),
               mk_gains(32768, 256, 16384), v_u, v_sat, "P12(df2)");
    end loop;

    report "PASS: tb_pid";
    std.env.finish;
    wait;
  end process p_test;

end architecture sim;

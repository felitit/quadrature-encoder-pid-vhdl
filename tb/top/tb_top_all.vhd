library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use ieee.math_real.all;
use std.textio.all;
use std.env.all;
use work.pme_pkg.all;

entity tb_top_all is
  generic (
    G_SCENARIO : natural range 0 to 7 := 0
  );
end entity tb_top_all;

architecture sim of tb_top_all is

  function q16_to_real(x : q16_t) return real is
  begin
    return real(to_integer(x)) / real(C_Q_ONE_RAW);
  end function q16_to_real;

  function real_to_q16(v : real) return q16_t is
    variable v_scaled : real;
  begin
    v_scaled := v * real(C_Q_ONE_RAW);
    if v_scaled >= real(C_Q16_MAX_RAW) then
      return C_Q16_MAX;
    elsif v_scaled <= -real(C_Q16_MAX_RAW) then
      return C_Q16_MIN;
    else
      return to_signed(integer(round(v_scaled)), C_Q_WIDTH);
    end if;
  end function real_to_q16;

  constant C_CLK_HALF : time := 10 ns; -- 50 MHz

  -- DUT & plant signals
  signal clk        : std_logic := '0';
  signal rst        : std_logic := '1';
  signal enc_a      : std_logic;
  signal enc_b      : std_logic;
  signal mode       : mode_t    := C_MODE_OFF;
  signal pos_ref    : q16_t     := C_Q16_ZERO;
  signal vel_ref    : q16_t     := C_Q16_ZERO;
  signal acc_ref    : q16_t     := C_Q16_ZERO;
  signal all_on     : std_logic := '0';
  signal t_load     : real      := 0.0;

  signal u_cmd      : q16_t;
  signal u_valid    : std_logic;
  signal ce_ctrl    : std_logic;
  signal mode_act   : mode_t;
  signal all_act    : std_logic;
  signal pos_cnt    : pos_cnt_t;
  signal pos_meas   : q16_t;
  signal vel_meas   : q16_t;
  signal acc_meas   : q16_t;
  signal meas_valid : std_logic;
  signal u_pos      : q16_t;
  signal u_vel      : q16_t;
  signal u_acc      : q16_t;
  signal pid_sat    : std_logic_vector(2 downto 0);
  signal enc_err    : std_logic;

  signal theta      : real;
  signal omega      : real;
  signal i_arm      : real;
  signal v_arm      : real;
  signal plant_cnt  : integer;

  -- Testbench control & monitor signals
  signal sim_done         : boolean := false;
  signal sc_active        : natural range 0 to 7 := 0;
  signal t_scen_start     : time := 0 ns;

  -- T5/T6 tracking signals
  signal max_pos_err      : real := 0.0;
  signal max_vel_err      : real := 0.0;
  signal t5_mean_vel      : real := 0.0;
  signal max_abs_u_cmd    : real := 0.0;
  signal max_abs_u_pos    : real := 0.0;
  signal max_abs_u_vel    : real := 0.0;
  signal max_abs_u_acc    : real := 0.0;

  -- T7 monitor enables & flags
  signal valid_cnt        : natural   := 0;
  signal t7_single_chk_en : std_logic := '0';
  signal t7_pos_nonzero   : boolean   := false;
  signal t7_re_en         : std_logic := '0';
  signal t7_vel_nonzero   : boolean   := false;
  signal t7_acc_nonzero   : boolean   := false;
  signal t7_off_chk_en    : std_logic := '0';

begin

  -- 50 MHz clock: starts '0', rising edges at 10, 30, 50... ns
  p_clk : process
  begin
    while not sim_done loop
      clk <= '0';
      wait for C_CLK_HALF;
      clk <= '1';
      wait for C_CLK_HALF;
    end loop;
    wait;
  end process p_clk;

  -- DUT: top
  i_top : entity work.top
    port map (
      clk        => clk,
      rst        => rst,
      enc_a      => enc_a,
      enc_b      => enc_b,
      mode       => mode,
      pos_ref    => pos_ref,
      vel_ref    => vel_ref,
      acc_ref    => acc_ref,
      gains_pos  => C_GAINS_ALL_POS,
      gains_vel  => C_GAINS_ALL_VEL,
      gains_acc  => C_GAINS_ALL_ACC,
      u_cmd      => u_cmd,
      u_valid    => u_valid,
      ce_ctrl    => ce_ctrl,
      mode_act   => mode_act,
      pos_cnt    => pos_cnt,
      pos_meas   => pos_meas,
      vel_meas   => vel_meas,
      acc_meas   => acc_meas,
      meas_valid => meas_valid,
      u_pos      => u_pos,
      u_vel      => u_vel,
      u_acc      => u_acc,
      pid_sat    => pid_sat,
      enc_err    => enc_err,
      all_on     => all_on,
      all_act    => all_act
    );

  -- Plant: DC motor
  i_motor : entity work.dc_motor
    port map (
      rst    => rst,
      u_cmd  => u_cmd,
      t_load => t_load,
      theta  => theta,
      omega  => omega,
      i_arm  => i_arm,
      v_arm  => v_arm
    );

  -- Plant: quadrature encoder generator
  i_enc_gen : entity work.encoder_gen
    port map (
      theta => theta,
      a     => enc_a,
      b     => enc_b,
      cnt   => plant_cnt,
      rst   => rst
    );

  -- Trapezoidal motion profile generator (§12.2), updated on falling edge after ce_ctrl
  p_profile : process
    variable v_ts  : real;
    variable v_x   : real;
    variable v_acc : real;
    variable v_vel : real;
    variable v_pos : real;
  begin
    loop
      wait until (ce_ctrl = '1') or (sc_active = 0) or (rst = '1') or sim_done;
      exit when sim_done;
      if sc_active = 0 or rst = '1' then
        pos_ref <= C_Q16_ZERO;
        vel_ref <= C_Q16_ZERO;
        acc_ref <= C_Q16_ZERO;
        wait until (sc_active >= 5 and rst = '0') or sim_done;
        exit when sim_done;
      elsif ce_ctrl = '1' then
        wait until falling_edge(clk) or (sc_active = 0) or (rst = '1') or sim_done;
        exit when sim_done;
        if sc_active >= 5 and rst = '0' then
          v_ts := real((now - t_scen_start) / 1 ns) * 1.0e-9;
          v_x  := v_ts - 0.010;
          if v_x < 0.0 then
            v_acc := 0.0;
            v_vel := 0.0;
            v_pos := 0.0;
          elsif v_x < 0.1 then
            v_acc := 150.0;
            v_vel := 150.0 * v_x;
            v_pos := 75.0 * v_x * v_x;
          elsif v_x < 0.2 then
            v_acc := 0.0;
            v_vel := 15.0;
            v_pos := 0.75 + 15.0 * (v_x - 0.1);
          elsif v_x < 0.3 then
            v_acc := -150.0;
            v_vel := 150.0 * (0.3 - v_x);
            v_pos := 3.0 - 75.0 * (0.3 - v_x) * (0.3 - v_x);
          else
            v_acc := 0.0;
            v_vel := 0.0;
            v_pos := 3.0;
          end if;
          acc_ref <= real_to_q16(v_acc);
          vel_ref <= real_to_q16(v_vel);
          pos_ref <= real_to_q16(v_pos);
        end if;
      end if;
    end loop;
    wait;
  end process p_profile;

  -- Check enc_err on both events and ce_ctrl levels
  p_enc_err : process(enc_err, ce_ctrl)
  begin
    if sc_active >= 5 and rst = '0' then
      assert enc_err = '0'
        report "tb_top_all: enc_err='1' in T" & integer'image(sc_active)
        severity failure;
    end if;
  end process p_enc_err;

  -- Check exact u_cmd = clamp(u_pos + u_vel + u_acc, C_U_MAX) on every u_valid
  p_chk_uvalid : process(u_valid)
    variable v_sum      : signed(33 downto 0);
    variable v_expected : q16_t;
  begin
    if sc_active >= 5 and rst = '0' and u_valid = '1' then
      assert enc_err = '0'
        report "tb_top_all: enc_err='1' on u_valid in T" & integer'image(sc_active)
        severity failure;
      v_sum      := resize(u_pos, 34) + resize(u_vel, 34) + resize(u_acc, 34);
      v_expected := clamp_q16(v_sum, C_U_MAX);
      assert u_cmd = v_expected
        report "tb_top_all: u_cmd /= clamp(u_pos+u_vel+u_acc) on u_valid in T" & integer'image(sc_active)
        severity failure;
    end if;
  end process p_chk_uvalid;

  -- Track max|u_*| and check |u_cmd| < 1.0 continuously
  p_mon_u : process(u_cmd, u_pos, u_vel, u_acc, sc_active, rst)
    variable v_max_cmd : real := 0.0;
    variable v_max_pos : real := 0.0;
    variable v_max_vel : real := 0.0;
    variable v_max_acc : real := 0.0;
    variable v_val     : real;
  begin
    if sc_active < 5 or rst = '1' then
      v_max_cmd     := 0.0;
      v_max_pos     := 0.0;
      v_max_vel     := 0.0;
      v_max_acc     := 0.0;
      max_abs_u_cmd <= 0.0;
      max_abs_u_pos <= 0.0;
      max_abs_u_vel <= 0.0;
      max_abs_u_acc <= 0.0;
    else
      -- T7 re-engages mid-motion: reaching the +/-1.0 clamp is expected there (SPEC 12.3)
      assert sc_active = 7 or abs(to_integer(u_cmd)) < C_U_MAX
        report "tb_top_all: |u_cmd| >= 1.0 in T" & integer'image(sc_active)
        severity failure;

      v_val := abs(q16_to_real(u_cmd));
      if v_val > v_max_cmd then v_max_cmd := v_val; end if;
      v_val := abs(q16_to_real(u_pos));
      if v_val > v_max_pos then v_max_pos := v_val; end if;
      v_val := abs(q16_to_real(u_vel));
      if v_val > v_max_vel then v_max_vel := v_val; end if;
      v_val := abs(q16_to_real(u_acc));
      if v_val > v_max_acc then v_max_acc := v_val; end if;

      max_abs_u_cmd <= v_max_cmd;
      max_abs_u_pos <= v_max_pos;
      max_abs_u_vel <= v_max_vel;
      max_abs_u_acc <= v_max_acc;
    end if;
  end process p_mon_u;

  -- Track continuous plant position/velocity errors for T5/T6
  p_mon_plant : process(theta, omega, sc_active, rst)
    variable v_max_pe : real    := 0.0;
    variable v_max_ve : real    := 0.0;
    variable v_pv_sum : real    := 0.0;
    variable v_pv_n   : natural := 0;
    variable v_pe     : real;
    variable v_ve     : real;
    variable v_ts     : time;
  begin
    if (sc_active /= 5 and sc_active /= 6) or rst = '1' then
      v_max_pe    := 0.0;
      v_max_ve    := 0.0;
      v_pv_sum    := 0.0;
      v_pv_n      := 0;
      max_pos_err <= 0.0;
      max_vel_err <= 0.0;
      t5_mean_vel <= 0.0;
    else
      v_pe := abs(q16_to_real(pos_ref) - (theta / MATH_2_PI));
      v_ve := abs(q16_to_real(vel_ref) - (omega / MATH_2_PI));
      if v_pe > v_max_pe then v_max_pe := v_pe; end if;
      if v_ve > v_max_ve then v_max_ve := v_ve; end if;
      max_pos_err <= v_max_pe;
      max_vel_err <= v_max_ve;

      if sc_active = 5 then
        v_ts := now - t_scen_start;
        if v_ts >= 150 ms and v_ts < 200 ms then
          v_pv_sum    := v_pv_sum + (omega / MATH_2_PI);
          v_pv_n      := v_pv_n + 1;
          t5_mean_vel <= v_pv_sum / real(v_pv_n);
        end if;
      end if;
    end if;
  end process p_mon_plant;

  -- T7 monitor + per-scenario u_valid counter
  p_mon_t7 : process
    variable v_prev_u_pos : q16_t   := C_Q16_ZERO;
    variable v_valid_cnt  : natural := 0;
  begin
    loop
      wait until rising_edge(clk) or sim_done;
      exit when sim_done;

      if sc_active < 5 or rst = '1' then
        v_valid_cnt := 0;
        valid_cnt   <= 0;
      elsif u_valid = '1' then
        v_valid_cnt := v_valid_cnt + 1;
        valid_cnt   <= v_valid_cnt;
      end if;

      if t7_single_chk_en = '1' then
        assert all_act = '0'
          report "T7 FAIL: all_act did not stay 0 during [60,80) ms"
          severity failure;
        assert u_vel = C_Q16_ZERO
          report "T7 FAIL: u_vel non-zero while all_act=0"
          severity failure;
        assert u_acc = C_Q16_ZERO
          report "T7 FAIL: u_acc non-zero while all_act=0"
          severity failure;
        assert u_cmd = v_prev_u_pos
          report "T7 FAIL: u_cmd did not track u_pos with 1-clk delay"
          severity failure;
        if u_pos /= C_Q16_ZERO then
          t7_pos_nonzero <= true;
        end if;
      elsif sc_active /= 7 or rst = '1' then
        t7_pos_nonzero <= false;
      end if;
      v_prev_u_pos := u_pos;

      if t7_re_en = '1' then
        if u_vel /= C_Q16_ZERO then
          t7_vel_nonzero <= true;
        end if;
        if u_acc /= C_Q16_ZERO then
          t7_acc_nonzero <= true;
        end if;
      else
        if sc_active /= 7 or rst = '1' then
          t7_vel_nonzero <= false;
          t7_acc_nonzero <= false;
        end if;
      end if;

      if t7_off_chk_en = '1' then
        assert u_valid = '0'
          report "T7 FAIL: u_valid non-zero after mode=00"
          severity failure;
        assert u_cmd = C_Q16_ZERO and u_pos = C_Q16_ZERO and
               u_vel = C_Q16_ZERO and u_acc = C_Q16_ZERO
          report "T7 FAIL: outputs non-zero after mode=00"
          severity failure;
      end if;
    end loop;
    wait;
  end process p_mon_t7;

  -- CSV logger: 100 us rate (20 clk after ce_ctrl); mode_act="ALL" when all_act='1' and mode_act/="00"
  p_csv : process
    file v_f      : text;
    variable v_st : file_open_status;
    variable v_ln : line;
    variable v_t  : real;
  begin
    file_open(v_st, v_f, "build/top/tb_top_all.csv", write_mode);
    assert v_st = open_ok
      report "tb_top_all: failed to open build/top/tb_top_all.csv"
      severity failure;
    write(v_ln, string'("scenario,t_s,mode_act,pos_ref,vel_ref,acc_ref,pos_meas,vel_meas,acc_meas,plant_pos,plant_vel,u_cmd,u_pos,u_vel,u_acc"));
    writeline(v_f, v_ln);

    loop
      wait until (ce_ctrl = '1') or sim_done;
      exit when sim_done;
      if sc_active >= 5 and rst = '0' then
        wait for 400 ns;
        exit when sim_done;
        if sc_active >= 5 and rst = '0' then
          v_t := real((now - t_scen_start) / 1 ns) * 1.0e-9;
          write(v_ln, sc_active);
          write(v_ln, string'(","));
          write(v_ln, v_t, right, 0, 6);
          write(v_ln, string'(","));
          if all_act = '1' and (mode_act = C_MODE_POS or
                                mode_act = C_MODE_VEL or
                                mode_act = C_MODE_ACC) then
            write(v_ln, string'("ALL"));
          else
            write(v_ln, mode_act);
          end if;
          write(v_ln, string'(","));
          write(v_ln, q16_to_real(pos_ref), right, 0, 6);
          write(v_ln, string'(","));
          write(v_ln, q16_to_real(vel_ref), right, 0, 6);
          write(v_ln, string'(","));
          write(v_ln, q16_to_real(acc_ref), right, 0, 6);
          write(v_ln, string'(","));
          write(v_ln, q16_to_real(pos_meas), right, 0, 6);
          write(v_ln, string'(","));
          write(v_ln, q16_to_real(vel_meas), right, 0, 6);
          write(v_ln, string'(","));
          write(v_ln, q16_to_real(acc_meas), right, 0, 6);
          write(v_ln, string'(","));
          write(v_ln, theta / MATH_2_PI, right, 0, 6);
          write(v_ln, string'(","));
          write(v_ln, omega / MATH_2_PI, right, 0, 6);
          write(v_ln, string'(","));
          write(v_ln, q16_to_real(u_cmd), right, 0, 6);
          write(v_ln, string'(","));
          write(v_ln, q16_to_real(u_pos), right, 0, 6);
          write(v_ln, string'(","));
          write(v_ln, q16_to_real(u_vel), right, 0, 6);
          write(v_ln, string'(","));
          write(v_ln, q16_to_real(u_acc), right, 0, 6);
          writeline(v_f, v_ln);
        end if;
      end if;
    end loop;

    file_close(v_f);
    wait;
  end process p_csv;

  -- Main scenario sequencer and checker
  p_main : process
    procedure do_reset is
    begin
      sc_active        <= 0;
      t7_single_chk_en <= '0';
      t7_re_en         <= '0';
      t7_off_chk_en    <= '0';
      rst              <= '1';
      mode             <= C_MODE_OFF;
      all_on           <= '0';
      t_load           <= 0.0;
      for i in 1 to 100 loop
        wait until rising_edge(clk);
      end loop;
      wait until falling_edge(clk);
      rst          <= '0';
      t_scen_start <= now;
    end procedure do_reset;

    variable v_t0          : time;
    variable v_t_cmd       : time;
    variable v_v40         : real;
    variable v_v110        : real;
    variable v_v240        : real;
    variable v_v310        : real;
    variable v_acc_pos     : real;
    variable v_acc_neg     : real;
    variable v_err_cnt     : integer;
    variable v_all_on_d1   : time;
    variable v_all_off_d   : time;
    variable v_all_on_d2   : time;
    variable v_mode_off_d  : time;
    variable v_vel_clks    : integer;
    variable v_acc_clks    : integer;
  begin
    for sc in 5 to 7 loop
      if G_SCENARIO = 0 or G_SCENARIO = sc then
        do_reset;
        v_t0 := now;
        sc_active <= sc;
        wait for 0 ns;

        case sc is
          when 5 =>
            -- T5: Unloaded profile, all_on='1', mode="01", 0.45 s
            mode   <= C_MODE_POS;
            all_on <= '1';

            wait for (v_t0 + 40 ms) - now;
            wait for 1 ns;
            v_v40 := omega / MATH_2_PI;

            wait for (v_t0 + 110 ms) - now;
            wait for 1 ns;
            v_v110 := omega / MATH_2_PI;

            wait for (v_t0 + 240 ms) - now;
            wait for 1 ns;
            v_v240 := omega / MATH_2_PI;

            wait for (v_t0 + 310 ms) - now;
            wait for 1 ns;
            v_v310 := omega / MATH_2_PI;

            wait for (v_t0 + 450 ms) - now;
            wait for 1 ns;

            v_acc_pos := (v_v110 - v_v40) / 0.07;
            v_acc_neg := (v_v310 - v_v240) / 0.07;
            v_err_cnt := to_integer(pos_cnt) - 12288;

            report "T5: max_pos_err=" & real'image(max_pos_err) &
                   " max_vel_err=" & real'image(max_vel_err) &
                   " acc_pos=" & real'image(v_acc_pos) &
                   " acc_neg=" & real'image(v_acc_neg) &
                   " mean_vel_150_200=" & real'image(t5_mean_vel) &
                   " err_cnt=" & integer'image(v_err_cnt) &
                   " max_u_pos=" & real'image(max_abs_u_pos) &
                   " max_u_vel=" & real'image(max_abs_u_vel) &
                   " max_u_acc=" & real'image(max_abs_u_acc) &
                   " max_u_cmd=" & real'image(max_abs_u_cmd) &
                   " valid_cnt=" & integer'image(valid_cnt);

            assert valid_cnt >= 4490
              report "T5 FAIL: valid_cnt < 4490"
              severity failure;

            assert max_pos_err <= 0.05
              report "T5 FAIL: max|pos_ref - plant_pos| > 0.05 rev"
              severity failure;
            assert max_vel_err <= 0.6
              report "T5 FAIL: max|vel_ref - plant_vel| > 0.6 rev/s"
              severity failure;
            assert abs(v_acc_pos - 150.0) <= 15.0
              report "T5 FAIL: plant acc [40,110) ms out of 150 +/- 10%"
              severity failure;
            assert abs(v_acc_neg + 150.0) <= 15.0
              report "T5 FAIL: plant acc [240,310) ms out of -150 +/- 10%"
              severity failure;
            assert abs(t5_mean_vel - 15.0) <= 0.3
              report "T5 FAIL: mean plant_vel [150,200) ms out of 15 +/- 0.3"
              severity failure;
            assert abs(v_err_cnt) <= 20
              report "T5 FAIL: |pos_cnt(0.45s) - 12288| > 20"
              severity failure;
            assert max_abs_u_pos >= 0.01 and max_abs_u_vel >= 0.01 and max_abs_u_acc >= 0.01
              report "T5 FAIL: one of max|u_pos/vel/acc| < 0.01"
              severity failure;
            assert enc_err = '0'
              report "T5 FAIL: enc_err='1' at end"
              severity failure;

          when 6 =>
            -- T6: Same profile + t_load = 0.05 N*m on [150, 250) ms, 0.45 s
            mode   <= C_MODE_POS;
            all_on <= '1';

            wait for (v_t0 + 150 ms) - now;
            t_load <= 0.05;

            wait for (v_t0 + 250 ms) - now;
            t_load <= 0.0;

            wait for (v_t0 + 450 ms) - now;
            wait for 1 ns;

            v_err_cnt := to_integer(pos_cnt) - 12288;

            report "T6: max_pos_err=" & real'image(max_pos_err) &
                   " err_cnt=" & integer'image(v_err_cnt) &
                   " max_u_cmd=" & real'image(max_abs_u_cmd) &
                   " valid_cnt=" & integer'image(valid_cnt);

            assert valid_cnt >= 4490
              report "T6 FAIL: valid_cnt < 4490"
              severity failure;

            assert max_pos_err <= 0.06
              report "T6 FAIL: max|pos_ref - plant_pos| > 0.06 rev"
              severity failure;
            assert abs(v_err_cnt) <= 30
              report "T6 FAIL: |pos_cnt(0.45s) - 12288| > 30"
              severity failure;
            assert enc_err = '0'
              report "T6 FAIL: enc_err='1' at end"
              severity failure;

          when 7 =>
            -- T7: Switching all_on and mode
            mode    <= C_MODE_POS;
            all_on  <= '1';
            v_t_cmd := now;

            while all_act /= '1' loop
              assert (now - v_t_cmd) <= 200 us
                report "T7 FAIL: all_act did not reach 1 within 200 us at start"
                severity failure;
              wait until rising_edge(clk);
              wait for 1 ns;
            end loop;
            v_all_on_d1 := now - v_t_cmd;
            assert v_all_on_d1 <= 200 us
              report "T7 FAIL: initial all_act=1 delay > 200 us"
              severity failure;

            -- t = 60 ms: all_on <= '0' (mode remains "01")
            wait for (v_t0 + 60 ms) - now;
            all_on  <= '0';
            v_t_cmd := now;

            while all_act /= '0' loop
              assert (now - v_t_cmd) <= 200 us
                report "T7 FAIL: all_act did not reach 0 within 200 us at 60 ms"
                severity failure;
              wait until rising_edge(clk);
              wait for 1 ns;
            end loop;
            v_all_off_d := now - v_t_cmd;
            assert v_all_off_d <= 200 us
              report "T7 FAIL: all_act=0 delay > 200 us"
              severity failure;

            assert u_pos /= C_Q16_ZERO
              report "T7 FAIL: u_pos was 0 before 60 ms all_act transition"
              severity failure;

            v_vel_clks := 0;
            v_acc_clks := 0;
            for d in 1 to 2 loop
              if u_vel = C_Q16_ZERO and u_acc = C_Q16_ZERO and u_pos = C_Q16_ZERO then
                exit;
              end if;
              wait until rising_edge(clk);
              wait for 1 ns;
              if u_vel = C_Q16_ZERO and v_vel_clks = 0 then
                v_vel_clks := d;
              end if;
              if u_acc = C_Q16_ZERO and v_acc_clks = 0 then
                v_acc_clks := d;
              end if;
            end loop;
            assert u_vel = C_Q16_ZERO and u_acc = C_Q16_ZERO and u_pos = C_Q16_ZERO
              report "T7 FAIL: u_pos/u_vel/u_acc did not clear within 2 clk after all_act=0"
              severity failure;

            t7_single_chk_en <= '1';

            -- t = 80 ms: all_on <= '1'
            wait for (v_t0 + 80 ms) - now;
            t7_single_chk_en <= '0';
            assert t7_pos_nonzero
              report "T7 FAIL: u_pos stayed 0 during [60,80) ms single-PID window"
              severity failure;
            all_on           <= '1';
            v_t_cmd          := now;

            while all_act /= '1' loop
              assert (now - v_t_cmd) <= 200 us
                report "T7 FAIL: all_act did not reach 1 within 200 us at 80 ms"
                severity failure;
              wait until rising_edge(clk);
              wait for 1 ns;
            end loop;
            v_all_on_d2 := now - v_t_cmd;
            assert v_all_on_d2 <= 200 us
              report "T7 FAIL: second all_act=1 delay > 200 us"
              severity failure;

            assert u_pos /= C_Q16_ZERO
              report "T7 FAIL: u_pos was 0 before 80 ms all_act transition"
              severity failure;

            for d in 1 to 2 loop
              if u_pos = C_Q16_ZERO then
                exit;
              end if;
              wait until rising_edge(clk);
              wait for 1 ns;
            end loop;
            assert u_pos = C_Q16_ZERO
              report "T7 FAIL: u_pos did not clear within 2 clk after all_act=1"
              severity failure;

            t7_re_en <= '1';

            -- t = 90 ms: mode <= "00"
            wait for (v_t0 + 90 ms) - now;
            t7_re_en <= '0';
            assert t7_vel_nonzero and t7_acc_nonzero
              report "T7 FAIL: u_vel or u_acc did not become non-zero after all_act=1"
              severity failure;

            mode    <= C_MODE_OFF;
            v_t_cmd := now;

            while not (mode_act = C_MODE_OFF and
                       u_cmd = C_Q16_ZERO and u_pos = C_Q16_ZERO and
                       u_vel = C_Q16_ZERO and u_acc = C_Q16_ZERO) loop
              assert (now - v_t_cmd) <= 200 us
                report "T7 FAIL: outputs did not all clear within 200 us of mode=00"
                severity failure;
              wait until rising_edge(clk);
              wait for 1 ns;
            end loop;
            v_mode_off_d := now - v_t_cmd;
            assert v_mode_off_d <= 200 us
              report "T7 FAIL: mode=00 clear delay > 200 us"
              severity failure;

            t7_off_chk_en <= '1';
            wait for (v_t0 + 95 ms) - now;
            t7_off_chk_en <= '0';
            assert enc_err = '0'
              report "T7 FAIL: enc_err='1' at end"
              severity failure;
            assert valid_cnt >= 890
              report "T7 FAIL: valid_cnt < 890"
              severity failure;

            report "T7: all_on_d1_us=" & real'image(real(v_all_on_d1 / 1 ns) / 1000.0) &
                   " all_off_d_us=" & real'image(real(v_all_off_d / 1 ns) / 1000.0) &
                   " all_on_d2_us=" & real'image(real(v_all_on_d2 / 1 ns) / 1000.0) &
                   " vel_clr_clks=" & integer'image(v_vel_clks) &
                   " acc_clr_clks=" & integer'image(v_acc_clks) &
                   " mode_off_d_us=" & real'image(real(v_mode_off_d / 1 ns) / 1000.0) &
                   " max_u_cmd=" & real'image(max_abs_u_cmd) &
                   " valid_cnt=" & integer'image(valid_cnt);

          when others =>
            null;
        end case;
      end if;
    end loop;

    sc_active <= 0;
    sim_done  <= true;
    wait for 100 ns;
    report "PASS: tb_top_all";
    finish;
  end process p_main;

end architecture sim;

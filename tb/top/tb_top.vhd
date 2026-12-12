library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use ieee.math_real.all;
use std.textio.all;
use std.env.all;
use work.pme_pkg.all;

entity tb_top is
  generic (
    G_SCENARIO : natural range 0 to 4 := 0
  );
end entity tb_top;

architecture sim of tb_top is

  function q16_to_real(x : q16_t) return real is
  begin
    return real(to_integer(x)) / real(C_Q_ONE_RAW);
  end function q16_to_real;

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

  signal u_cmd      : q16_t;
  signal u_valid    : std_logic;
  signal ce_ctrl    : std_logic;
  signal mode_act   : mode_t;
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
  signal sim_done      : boolean := false;
  signal sc_active     : natural range 0 to 4 := 0;
  signal t_scen_start  : time := 0 ns;
  signal t_step_time   : time := 0 ns;

  -- T1 monitor
  signal t1_track_en   : std_logic := '0';
  signal t1_max_cnt    : integer   := integer'low;
  signal t1_in_band    : boolean   := false;
  signal t1_settle_t   : time      := 0 ns;

  -- T2 monitor
  signal t2_track_en     : std_logic := '0';
  signal t2_max_v        : real      := -1.0e9;
  signal t2_in_band      : boolean   := false;
  signal t2_settle_t     : time      := 0 ns;
  signal t2_plant_v_mean : real      := 0.0;
  signal t2_meas_v_mean  : real      := 0.0;
  signal t2_meas_v_pp    : real      := 0.0;

  -- T3 monitor
  signal t3_acc_mean     : real      := 0.0;
  signal t3_acc_std      : real      := 0.0;
  signal t3_max_abs_u    : real      := 0.0;

  -- T4 monitor
  signal t4_track_en     : std_logic := '0';
  signal t4_max_cnt      : integer   := integer'low;
  signal t4_off_chk_en   : std_logic := '0';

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
      gains_pos  => C_GAINS_POS,
      gains_vel  => C_GAINS_VEL,
      gains_acc  => C_GAINS_ACC,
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
      enc_err    => enc_err
    );

  -- Plant: DC motor
  i_motor : entity work.dc_motor
    port map (
      rst    => rst,
      u_cmd  => u_cmd,
      t_load => 0.0,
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

  -- Event-driven encoder error check (all scenarios)
  p_enc_err : process(enc_err)
  begin
    if sc_active > 0 and rst = '0' then
      assert enc_err = '0'
        report "tb_top: enc_err asserted in scenario " & integer'image(sc_active)
        severity failure;
    end if;
  end process p_enc_err;

  -- Event-driven position monitor for T1 and T4
  p_mon_pos : process(pos_cnt, t1_track_en, t4_track_en)
    variable v_t1_max     : integer := integer'low;
    variable v_t1_in_band : boolean := false;
    variable v_t1_settle  : time    := 0 ns;
    variable v_t4_max     : integer := integer'low;
    variable v_cnt        : integer;
  begin
    if t1_track_en = '0' then
      v_t1_max     := integer'low;
      v_t1_in_band := false;
      v_t1_settle  := 0 ns;
      t1_max_cnt   <= integer'low;
      t1_in_band   <= false;
      t1_settle_t  <= 0 ns;
    else
      v_cnt := to_integer(pos_cnt);
      if v_cnt > v_t1_max then
        v_t1_max := v_cnt;
      end if;
      if abs(v_cnt - 4096) <= 82 then
        if not v_t1_in_band then
          v_t1_in_band := true;
          v_t1_settle  := now - t_step_time;
        end if;
      else
        v_t1_in_band := false;
      end if;
      t1_max_cnt  <= v_t1_max;
      t1_in_band  <= v_t1_in_band;
      t1_settle_t <= v_t1_settle;
    end if;

    if t4_track_en = '0' then
      v_t4_max   := integer'low;
      t4_max_cnt <= integer'low;
    else
      v_cnt := to_integer(pos_cnt);
      if v_cnt > v_t4_max then
        v_t4_max := v_cnt;
      end if;
      t4_max_cnt <= v_t4_max;
    end if;
  end process p_mon_pos;

  -- Event-driven plant velocity monitor for T2 (1 us rate)
  p_mon_omega : process(omega, t2_track_en)
    variable v_max_v    : real    := -1.0e9;
    variable v_in_band  : boolean := false;
    variable v_settle   : time    := 0 ns;
    variable v_pv_sum   : real    := 0.0;
    variable v_pv_n     : natural := 0;
    variable v_vp       : real;
    variable v_ts       : time;
  begin
    if t2_track_en = '0' then
      v_max_v         := -1.0e9;
      v_in_band       := false;
      v_settle        := 0 ns;
      v_pv_sum        := 0.0;
      v_pv_n          := 0;
      t2_max_v        <= -1.0e9;
      t2_in_band      <= false;
      t2_settle_t     <= 0 ns;
      t2_plant_v_mean <= 0.0;
    else
      v_vp := omega / MATH_2_PI;
      if v_vp > v_max_v then
        v_max_v := v_vp;
      end if;
      if v_vp >= 19.0 and v_vp <= 21.0 then
        if not v_in_band then
          v_in_band := true;
          v_settle  := now - t_step_time;
        end if;
      else
        v_in_band := false;
      end if;
      v_ts := now - t_scen_start;
      if v_ts >= 200 ms and v_ts < 300 ms then
        v_pv_sum := v_pv_sum + v_vp;
        v_pv_n   := v_pv_n + 1;
        t2_plant_v_mean <= v_pv_sum / real(v_pv_n);
      end if;
      t2_max_v    <= v_max_v;
      t2_in_band  <= v_in_band;
      t2_settle_t <= v_settle;
    end if;
  end process p_mon_omega;

  -- Event-driven measurement monitor on meas_valid (10 kHz) for T2 & T3
  p_mon_meas : process(meas_valid, sc_active, rst)
    variable v_t2_sum   : real    := 0.0;
    variable v_t2_n     : natural := 0;
    variable v_t2_min   : real    := 1.0e9;
    variable v_t2_max   : real    := -1.0e9;
    variable v_t3_sum   : real    := 0.0;
    variable v_t3_sq    : real    := 0.0;
    variable v_t3_n     : natural := 0;
    variable v_ts       : time;
    variable v_vm       : real;
    variable v_am       : real;
    variable v_mean     : real;
    variable v_var      : real;
  begin
    if sc_active /= 2 or rst = '1' then
      v_t2_sum := 0.0;
      v_t2_n   := 0;
      v_t2_min := 1.0e9;
      v_t2_max := -1.0e9;
    elsif rising_edge(meas_valid) then
      v_ts := now - t_scen_start;
      if v_ts >= 200 ms and v_ts < 300 ms then
        v_vm     := q16_to_real(vel_meas);
        v_t2_sum := v_t2_sum + v_vm;
        v_t2_n   := v_t2_n + 1;
        if v_vm < v_t2_min then v_t2_min := v_vm; end if;
        if v_vm > v_t2_max then v_t2_max := v_vm; end if;
        t2_meas_v_mean <= v_t2_sum / real(v_t2_n);
        t2_meas_v_pp   <= v_t2_max - v_t2_min;
      end if;
    end if;

    if sc_active /= 3 or rst = '1' then
      v_t3_sum := 0.0;
      v_t3_sq  := 0.0;
      v_t3_n   := 0;
    elsif rising_edge(meas_valid) then
      v_ts := now - t_scen_start;
      if v_ts >= 60 ms and v_ts < 210 ms then
        v_am     := q16_to_real(acc_meas);
        v_t3_sum := v_t3_sum + v_am;
        v_t3_sq  := v_t3_sq + v_am * v_am;
        v_t3_n   := v_t3_n + 1;
        v_mean   := v_t3_sum / real(v_t3_n);
        v_var    := (v_t3_sq / real(v_t3_n)) - (v_mean * v_mean);
        if v_var < 0.0 then
          v_var := 0.0;
        end if;
        t3_acc_mean <= v_mean;
        t3_acc_std  <= sqrt(v_var);
      end if;
    end if;
  end process p_mon_meas;

  -- Event-driven u_cmd monitor for T3 saturation check
  p_mon_ucmd : process(u_cmd, sc_active, rst)
    variable v_max_u : real := 0.0;
    variable v_u     : real;
  begin
    if sc_active /= 3 or rst = '1' then
      v_max_u      := 0.0;
      t3_max_abs_u <= 0.0;
    else
      v_u := abs(q16_to_real(u_cmd));
      if v_u > v_max_u then
        v_max_u := v_u;
      end if;
      t3_max_abs_u <= v_max_u;
      assert abs(to_integer(u_cmd)) < C_U_MAX
        report "T3: u_cmd saturated (|u_cmd| >= 1.0)"
        severity failure;
    end if;
  end process p_mon_ucmd;

  -- Event-driven T4 off-mode zero check
  p_mon_t4_off : process(u_cmd, u_pos, u_vel, u_acc, t4_off_chk_en)
  begin
    if t4_off_chk_en = '1' then
      assert u_cmd = C_Q16_ZERO
        report "T4: u_cmd non-zero in mode 00"
        severity failure;
      assert u_pos = C_Q16_ZERO
        report "T4: u_pos non-zero in mode 00"
        severity failure;
      assert u_vel = C_Q16_ZERO
        report "T4: u_vel non-zero in mode 00"
        severity failure;
      assert u_acc = C_Q16_ZERO
        report "T4: u_acc non-zero in mode 00"
        severity failure;
    end if;
  end process p_mon_t4_off;

  -- CSV logger: one row every 100 us (20 clk after ce_ctrl)
  p_csv : process
    file v_f      : text;
    variable v_st : file_open_status;
    variable v_ln : line;
    variable v_t  : real;
  begin
    file_open(v_st, v_f, "build/top/tb_top.csv", write_mode);
    assert v_st = open_ok
      report "tb_top: failed to open build/top/tb_top.csv"
      severity failure;
    write(v_ln, string'("scenario,t_s,mode_act,pos_ref,vel_ref,acc_ref,pos_meas,vel_meas,acc_meas,plant_pos,plant_vel,u_cmd,u_pos,u_vel,u_acc"));
    writeline(v_f, v_ln);

    loop
      wait until (ce_ctrl = '1') or sim_done;
      exit when sim_done;
      if sc_active > 0 then
        wait for 400 ns;
        exit when sim_done;
        if sc_active > 0 then
          v_t := real((now - t_scen_start) / 1 ns) * 1.0e-9;
          write(v_ln, sc_active);
          write(v_ln, string'(","));
          write(v_ln, v_t, right, 0, 6);
          write(v_ln, string'(","));
          write(v_ln, mode_act);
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
      sc_active     <= 0;
      t1_track_en   <= '0';
      t2_track_en   <= '0';
      t4_track_en   <= '0';
      t4_off_chk_en <= '0';
      rst           <= '1';
      mode          <= C_MODE_OFF;
      pos_ref       <= C_Q16_ZERO;
      vel_ref       <= C_Q16_ZERO;
      acc_ref       <= C_Q16_ZERO;
      for i in 1 to 100 loop
        wait until rising_edge(clk);
      end loop;
      wait until falling_edge(clk);
      rst          <= '0';
      t_scen_start <= now;
    end procedure do_reset;

    -- T1 locals
    variable v_t1_ovs_pct   : real;
    variable v_t1_settle_s  : real;
    variable v_t1_err_cnt   : integer;

    -- T2 locals
    variable v_t2_ovs_pct   : real;
    variable v_t2_settle_s  : real;

    -- T3 locals
    variable v_t3_v60       : real;
    variable v_t3_v210      : real;
    variable v_t3_v260      : real;
    variable v_t3_v410      : real;
    variable v_t3_v450      : real;
    variable v_t3_acc_pos   : real;
    variable v_t3_acc_neg   : real;

    -- T4 locals
    variable v_t4_vel_clks  : integer;
    variable v_t4_pos_clks  : integer;
    variable v_t4_err_400   : integer;
    variable v_t4_off_cmd_t : time;
    variable v_t4_off_delay : time;
    variable v_t4_max_rev   : real;
    variable v_t0           : time;
  begin
    for sc in 1 to 4 loop
      if G_SCENARIO = 0 or G_SCENARIO = sc then
        do_reset;
        v_t0 := now;
        sc_active <= sc;
        wait for 0 ns;

        case sc is
          when 1 =>
            -- T1: Position step (0 -> 1.0 rev at 10 ms), 0.35 s
            mode <= C_MODE_POS;
            wait for (v_t0 + 10 ms) - now;
            pos_ref     <= C_Q16_ONE;
            t_step_time <= now;
            t1_track_en <= '1';
            wait for (v_t0 + 350 ms) - now;

            v_t1_ovs_pct  := (real(t1_max_cnt - 4096) / 4096.0) * 100.0;
            v_t1_settle_s := real(t1_settle_t / 1 ns) * 1.0e-9;
            v_t1_err_cnt  := abs(to_integer(pos_cnt) - 4096);

            report "T1: overshoot=" & real'image(v_t1_ovs_pct) &
                   "% settle_s=" & real'image(v_t1_settle_s) &
                   " final_err_cnt=" & integer'image(v_t1_err_cnt);

            assert v_t1_ovs_pct < 10.0
              report "T1 FAIL: overshoot >= 10%"
              severity failure;
            assert t1_in_band and (t1_settle_t <= 250 ms)
              report "T1 FAIL: settling time > 0.25 s"
              severity failure;
            assert v_t1_err_cnt <= 3
              report "T1 FAIL: final error > 3 counts"
              severity failure;

          when 2 =>
            -- T2: Velocity step (0 -> 20 rev/s at 10 ms), 0.30 s
            mode <= C_MODE_VEL;
            wait for (v_t0 + 10 ms) - now;
            vel_ref     <= q16_from_int(20);
            t_step_time <= now;
            t2_track_en <= '1';
            wait for (v_t0 + 300 ms) - now;

            v_t2_ovs_pct  := ((t2_max_v - 20.0) / 20.0) * 100.0;
            v_t2_settle_s := real(t2_settle_t / 1 ns) * 1.0e-9;

            report "T2: overshoot=" & real'image(v_t2_ovs_pct) &
                   "% settle_s=" & real'image(v_t2_settle_s) &
                   " mean_vel_meas=" & real'image(t2_meas_v_mean) &
                   " mean_plant_vel=" & real'image(t2_plant_v_mean) &
                   " vel_meas_pp=" & real'image(t2_meas_v_pp);

            assert v_t2_ovs_pct <= 10.0
              report "T2 FAIL: plant speed overshoot > 10%"
              severity failure;
            assert t2_in_band and (t2_settle_t <= 120 ms)
              report "T2 FAIL: settling time > 0.12 s"
              severity failure;
            assert abs(t2_meas_v_mean - 20.0) <= 0.2
              report "T2 FAIL: mean vel_meas out of 20 +/- 0.2"
              severity failure;
            assert abs(t2_plant_v_mean - 20.0) <= 0.3
              report "T2 FAIL: mean plant_vel out of 20 +/- 0.3"
              severity failure;
            assert t2_meas_v_pp <= 0.5
              report "T2 FAIL: vel_meas peak-to-peak > 0.5 rev/s"
              severity failure;

          when 3 =>
            -- T3: Acceleration (+150 rev/s^2 10..210 ms, -150 210..410 ms), 0.45 s
            mode <= C_MODE_ACC;
            wait for (v_t0 + 10 ms) - now;
            acc_ref <= q16_from_int(150);

            wait for (v_t0 + 60 ms) - now;
            wait for 1 ns;
            v_t3_v60 := omega / MATH_2_PI;

            wait for (v_t0 + 210 ms) - now;
            acc_ref <= q16_from_int(-150);
            wait for 1 ns;
            v_t3_v210 := omega / MATH_2_PI;

            wait for (v_t0 + 260 ms) - now;
            wait for 1 ns;
            v_t3_v260 := omega / MATH_2_PI;

            wait for (v_t0 + 410 ms) - now;
            acc_ref <= C_Q16_ZERO;
            wait for 1 ns;
            v_t3_v410 := omega / MATH_2_PI;

            wait for (v_t0 + 450 ms) - now;
            wait for 1 ns;
            v_t3_v450 := omega / MATH_2_PI;

            v_t3_acc_pos := (v_t3_v210 - v_t3_v60) / 0.15;
            v_t3_acc_neg := (v_t3_v410 - v_t3_v260) / 0.15;

            report "T3: plant_acc_pos=" & real'image(v_t3_acc_pos) &
                   " plant_acc_neg=" & real'image(v_t3_acc_neg) &
                   " acc_meas_mean=" & real'image(t3_acc_mean) &
                   " acc_meas_std=" & real'image(t3_acc_std) &
                   " max_abs_u=" & real'image(t3_max_abs_u) &
                   " final_plant_vel=" & real'image(v_t3_v450);

            assert abs(v_t3_acc_pos - 150.0) <= 15.0
              report "T3 FAIL: plant positive acc out of 150 +/- 10%"
              severity failure;
            assert abs(v_t3_acc_neg + 150.0) <= 15.0
              report "T3 FAIL: plant negative acc out of -150 +/- 10%"
              severity failure;
            assert abs(t3_acc_mean - 150.0) <= 15.0
              report "T3 FAIL: mean acc_meas out of 150 +/- 10%"
              severity failure;
            assert t3_acc_std <= 30.0
              report "T3 FAIL: acc_meas std > 30 rev/s^2"
              severity failure;
            assert t3_max_abs_u < 1.0
              report "T3 FAIL: max|u_cmd| >= 1.0"
              severity failure;
            assert abs(v_t3_v450) <= 3.0
              report "T3 FAIL: |plant_vel(0.45s)| > 3 rev/s"
              severity failure;

          when 4 =>
            -- T4: Mode switching: 10 (0..100ms) -> 01 (100..400ms) -> 00 (400..450ms)
            pos_ref <= q16_from_int(2);
            vel_ref <= q16_from_int(10);
            mode    <= C_MODE_VEL;

            -- Transition 10 -> 01 at 100 ms
            wait for (v_t0 + 100 ms) - now;
            mode <= C_MODE_POS;
            loop
              wait until rising_edge(clk);
              wait for 1 ns;
              exit when mode_act = C_MODE_POS;
              assert (now - (v_t0 + 100 ms)) <= 200 us
                report "T4 FAIL: mode_act did not follow mode within 200 us"
                severity failure;
            end loop;

            v_t4_vel_clks := 0;
            if u_vel /= C_Q16_ZERO then
              for d in 1 to 2 loop
                wait until rising_edge(clk);
                wait for 1 ns;
                if u_vel = C_Q16_ZERO then
                  v_t4_vel_clks := d;
                  exit;
                end if;
              end loop;
            end if;
            assert u_vel = C_Q16_ZERO
              report "T4 FAIL: u_vel did not clear within 2 clk after mode_act=01"
              severity failure;

            t4_track_en <= '1';

            -- Transition 01 -> 00 at 400 ms
            wait for (v_t0 + 400 ms) - now;
            v_t4_err_400 := abs(to_integer(pos_cnt) - 8192);
            assert v_t4_err_400 <= 3
              report "T4 FAIL: |pos_cnt(0.4s) - 8192| > 3"
              severity failure;

            mode           <= C_MODE_OFF;
            v_t4_off_cmd_t := now;
            loop
              wait until rising_edge(clk);
              wait for 1 ns;
              exit when mode_act = C_MODE_OFF;
              assert (now - v_t4_off_cmd_t) <= 200 us
                report "T4 FAIL: mode_act did not follow mode within 200 us"
                severity failure;
            end loop;

            v_t4_pos_clks := 0;
            if u_pos /= C_Q16_ZERO then
              for d in 1 to 2 loop
                wait until rising_edge(clk);
                wait for 1 ns;
                if u_pos = C_Q16_ZERO then
                  v_t4_pos_clks := d;
                  exit;
                end if;
              end loop;
            end if;
            assert u_pos = C_Q16_ZERO
              report "T4 FAIL: u_pos did not clear within 2 clk after mode_act=00"
              severity failure;

            while u_cmd /= C_Q16_ZERO loop
              wait until rising_edge(clk);
              wait for 1 ns;
              assert (now - v_t4_off_cmd_t) <= 200 us
                report "T4 FAIL: u_cmd did not reach 0 within 200 us of mode=00"
                severity failure;
            end loop;
            v_t4_off_delay := now - v_t4_off_cmd_t;
            assert v_t4_off_delay <= 200 us
              report "T4 FAIL: u_cmd=0 delay > 200 us"
              severity failure;

            t4_off_chk_en <= '1';
            wait for (v_t0 + 450 ms) - now;
            t4_off_chk_en <= '0';

            v_t4_max_rev := real(t4_max_cnt) / real(C_COUNTS_PER_REV);

            report "T4: max_pos_cnt=" & integer'image(t4_max_cnt) &
                   " (" & real'image(v_t4_max_rev) & " rev)" &
                   " err_400ms_cnt=" & integer'image(v_t4_err_400) &
                   " vel_clr_clks=" & integer'image(v_t4_vel_clks) &
                   " pos_clr_clks=" & integer'image(v_t4_pos_clks) &
                   " off_delay_us=" & real'image(real(v_t4_off_delay / 1 ns) / 1000.0);

            assert t4_max_cnt <= 8602
              report "T4 FAIL: max pos_cnt after transition > 8602 (2.1 rev)"
              severity failure;

          when others =>
            null;
        end case;
      end if;
    end loop;

    sc_active <= 0;
    sim_done  <= true;
    wait for 100 ns;
    report "PASS: tb_top";
    finish;
  end process p_main;

end architecture sim;

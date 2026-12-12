library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use ieee.math_real.all;
use std.env.all;
use work.pme_pkg.all;

entity tb_dc_motor is
end entity tb_dc_motor;

architecture sim of tb_dc_motor is
  constant C_DT : time := 1 us;

  signal rst          : std_logic := '1';
  signal u_cmd        : q16_t     := C_Q16_ZERO;
  signal t_load       : real      := 0.0;
  signal theta        : real      := 0.0;
  signal omega        : real      := 0.0;
  signal i_arm        : real      := 0.0;
  signal v_arm        : real      := 0.0;
  signal enc_a        : std_logic := '0';
  signal enc_b        : std_logic := '0';
  signal enc_cnt      : integer   := 0;

  signal tb_x4_cnt     : integer := 0;
  signal check_pos_dir : boolean := false;
  signal check_neg_dir : boolean := false;
  signal l8_cnt_steps  : natural := 0;
  signal l8_max_dc     : natural := 0;
begin

  i_motor : entity work.dc_motor
    generic map (
      G_DT => C_DT
    )
    port map (
      rst    => rst,
      u_cmd  => u_cmd,
      t_load => t_load,
      theta  => theta,
      omega  => omega,
      i_arm  => i_arm,
      v_arm  => v_arm
    );

  i_enc_gen : entity work.encoder_gen
    generic map (
      G_CPR => C_COUNTS_PER_REV
    )
    port map (
      theta => theta,
      a     => enc_a,
      b     => enc_b,
      cnt   => enc_cnt,
      rst   => rst
    );

  -- Behavioral x4 quadrature decoder + direction checker (L4, L5)
  p_x4_dec : process(enc_a, enc_b, rst)
    variable v_prev_ab : std_logic_vector(1 downto 0) := "00";
    variable v_cur_ab  : std_logic_vector(1 downto 0);
    variable v_x4      : integer := 0;
    variable v_delta   : integer;
  begin
    if rst = '1' then
      v_x4      := 0;
      v_prev_ab := "00";
      tb_x4_cnt <= 0;
    else
      v_cur_ab := enc_a & enc_b;
      v_delta  := 0;

      if v_cur_ab /= v_prev_ab then
        -- Direction checks on rising edges
        if check_pos_dir and v_prev_ab(1) = '0' and v_cur_ab(1) = '1' then
          assert enc_b = '0'
            report "L4 FAIL: A rising edge while B /= '0' (expected A leading)"
            severity failure;
        end if;
        if check_neg_dir and v_prev_ab(0) = '0' and v_cur_ab(0) = '1' then
          assert enc_a = '0'
            report "L5 FAIL: B rising edge while A /= '0' (expected B leading)"
            severity failure;
        end if;

        case v_prev_ab & v_cur_ab is
          -- Forward (+1): 00->10->11->01->00
          when "0010" | "1011" | "1101" | "0100" =>
            v_delta := 1;
          -- Backward (-1): 00->01->11->10->00
          when "0001" | "0111" | "1110" | "1000" =>
            v_delta := -1;
          when others =>
            assert false
              report "L4/L5 FAIL: invalid AB quadrature transition"
              severity failure;
        end case;

        v_x4      := v_x4 + v_delta;
        v_prev_ab := v_cur_ab;
        tb_x4_cnt <= v_x4;

        assert v_x4 = enc_cnt
          report "L4 FAIL: x4 counter (" & integer'image(v_x4) &
                 ") /= enc_cnt (" & integer'image(enc_cnt) & ") on edge"
          severity failure;
      end if;
    end if;
  end process p_x4_dec;

  -- Independent L8 monitor: verify |delta enc_cnt| <= 1 on every count change when rst = '0'
  p_l8_skip_mon : process(enc_cnt, rst)
    variable v_prev_c : integer := 0;
    variable v_dc     : natural;
  begin
    if rst = '1' then
      v_prev_c := enc_cnt;
    elsif enc_cnt /= v_prev_c then
      v_dc := abs(enc_cnt - v_prev_c);
      assert v_dc <= 1
        report "L8 FAIL: count skip observed on enc_cnt (delta=" & integer'image(v_dc) & ")"
        severity failure;
      if v_dc > l8_max_dc then
        l8_max_dc <= v_dc;
      end if;
      l8_cnt_steps <= l8_cnt_steps + 1;
      v_prev_c     := enc_cnt;
    end if;
  end process p_l8_skip_mon;

  p_stim : process
    variable v_prev_cnt : integer := 0;
    variable v_rev      : real;
    variable v_speed    : real;

    procedure step_us(constant N : in positive) is
    begin
      for k in 1 to N loop
        wait for C_DT;
        wait for 0 ns;
        wait for 0 ns;
        wait for 0 ns;
      end loop;
    end procedure step_us;

    procedure reset_plant is
    begin
      check_pos_dir <= false;
      check_neg_dir <= false;
      rst           <= '1';
      -- L1: apply non-zero u_cmd (0.5 -> 6.0 V) and t_load while rst = '1'
      u_cmd         <= to_signed(32768, C_Q_WIDTH);
      t_load        <= 0.05;
      step_us(5);

      assert theta = 0.0
        report "L1 FAIL: theta /= 0.0 under rst"
        severity failure;
      assert omega = 0.0
        report "L1 FAIL: omega /= 0.0 under rst"
        severity failure;
      assert i_arm = 0.0
        report "L1 FAIL: i_arm /= 0.0 under rst"
        severity failure;
      assert enc_a = '0' and enc_b = '0'
        report "L1 FAIL: encoder A/B /= '0' under rst"
        severity failure;
      assert enc_cnt = 0 and tb_x4_cnt = 0
        report "L1 FAIL: cnt /= 0 under rst"
        severity failure;
      assert v_arm = 6.0
        report "L1 FAIL: v_arm = " & real'image(v_arm) & " expected 6.0 under rst with u=0.5"
        severity failure;

      u_cmd  <= C_Q16_ZERO;
      t_load <= 0.0;
      step_us(5);

      assert v_arm = 0.0
        report "L1 FAIL: v_arm /= 0.0 after u_cmd cleared under rst"
        severity failure;

      rst <= '0';
      wait for 0 ns;
      wait for 0 ns;
      wait for 0 ns;
    end procedure reset_plant;
  begin
    ---------------------------------------------------------------------------
    -- L1: Reset state check
    ---------------------------------------------------------------------------
    reset_plant;

    ---------------------------------------------------------------------------
    -- L2 + L4: u = 0.5 (32768), 0.5 s; open-loop checkpoints + dir/monotonicity
    ---------------------------------------------------------------------------
    u_cmd         <= to_signed(32768, C_Q_WIDTH);
    check_pos_dir <= true;
    wait for 0 ns;
    v_prev_cnt := enc_cnt;

    for k in 1 to 500_000 loop
      step_us(1);

      -- L4: monotonic non-decreasing cnt and exact x4 match at every step
      assert enc_cnt >= v_prev_cnt
        report "L4 FAIL: enc_cnt decreased during positive drive at step " & integer'image(k)
        severity failure;
      assert tb_x4_cnt = enc_cnt
        report "L4 FAIL: tb_x4_cnt /= enc_cnt at step " & integer'image(k)
        severity failure;
      v_prev_cnt := enc_cnt;

      if k = 1_000 then
        -- t = 1 ms: i(1 ms) = 5.17 A +/- 3%
        assert abs(i_arm - 5.17) <= 0.03 * 5.17
          report "L2 FAIL: i(1 ms) = " & real'image(i_arm) & " expected 5.17 +/- 3%"
          severity failure;
      elsif k = 101_200 then
        -- t = 0.1012 s: speed = 17.11 rev/s +/- 2%
        v_speed := omega / MATH_2_PI;
        assert abs(v_speed - 17.11) <= 0.02 * 17.11
          report "L2 FAIL: speed(0.1012 s) = " & real'image(v_speed) & " expected 17.11 +/- 2%"
          severity failure;
      end if;
    end loop;

    -- t = 0.5 s: speed = 26.87 rev/s +/- 1%, theta = 10.81 rev +/- 1%
    v_speed := omega / MATH_2_PI;
    v_rev   := theta / MATH_2_PI;
    assert abs(v_speed - 26.87) <= 0.01 * 26.87
      report "L2 FAIL: speed(0.5 s) = " & real'image(v_speed) & " expected 26.87 +/- 1%"
      severity failure;
    assert abs(v_rev - 10.81) <= 0.01 * 10.81
      report "L2 FAIL: theta(0.5 s) = " & real'image(v_rev) & " expected 10.81 +/- 1%"
      severity failure;
    assert enc_cnt > 0
      report "L4 FAIL: enc_cnt did not increase after L2"
      severity failure;

    ---------------------------------------------------------------------------
    -- L3: u = 1.0 (65536), 0.5 s
    ---------------------------------------------------------------------------
    reset_plant;
    u_cmd <= C_Q16_ONE;
    wait for 0 ns;

    step_us(500_000);
    v_speed := omega / MATH_2_PI;
    assert abs(v_speed - 53.75) <= 0.01 * 53.75
      report "L3 FAIL: speed(0.5 s) = " & real'image(v_speed) & " expected 53.75 +/- 1%"
      severity failure;
    assert tb_x4_cnt = enc_cnt and enc_cnt > 0
      report "L3 FAIL: x4/cnt mismatch after L3"
      severity failure;

    ---------------------------------------------------------------------------
    -- L5: u = -0.5 (-32768), 0.2 s; reverse direction + monotonicity
    ---------------------------------------------------------------------------
    reset_plant;
    u_cmd         <= to_signed(-32768, C_Q_WIDTH);
    check_neg_dir <= true;
    wait for 0 ns;
    v_prev_cnt := enc_cnt;

    for k in 1 to 200_000 loop
      step_us(1);
      assert omega < 0.0
        report "L5 FAIL: omega >= 0 during negative drive at step " & integer'image(k)
        severity failure;
      assert enc_cnt <= v_prev_cnt
        report "L5 FAIL: enc_cnt increased during negative drive at step " & integer'image(k)
        severity failure;
      assert tb_x4_cnt = enc_cnt
        report "L5 FAIL: tb_x4_cnt /= enc_cnt at step " & integer'image(k)
        severity failure;
      v_prev_cnt := enc_cnt;
    end loop;

    assert enc_cnt < 0
      report "L5 FAIL: enc_cnt did not go negative after L5"
      severity failure;

    ---------------------------------------------------------------------------
    -- L6: Voltage clipping u = 2.0 (131072) -> v_arm = 12.0 V exact
    ---------------------------------------------------------------------------
    reset_plant;
    u_cmd <= to_signed(131072, C_Q_WIDTH);
    wait for 0 ns;
    step_us(1);
    assert v_arm = 12.0
      report "L6 FAIL: v_arm = " & real'image(v_arm) & " expected 12.0"
      severity failure;

    u_cmd <= to_signed(-131072, C_Q_WIDTH);
    wait for 0 ns;
    step_us(1);
    assert v_arm = -12.0
      report "L6 FAIL: v_arm = " & real'image(v_arm) & " expected -12.0"
      severity failure;

    ---------------------------------------------------------------------------
    -- L7: Load torque u = 0.5, t_load = 0.05 N*m, 0.5 s
    ---------------------------------------------------------------------------
    reset_plant;
    u_cmd  <= to_signed(32768, C_Q_WIDTH);
    t_load <= 0.05;
    wait for 0 ns;

    step_us(500_000);
    v_speed := omega / MATH_2_PI;
    assert abs(v_speed - 20.47) <= 0.02 * 20.47
      report "L7 FAIL: speed(0.5 s) with load = " & real'image(v_speed) & " expected 20.47 +/- 2%"
      severity failure;

    ---------------------------------------------------------------------------
    -- L8: Verify independent monitor saw full 0.5 s runs with |delta enc_cnt| <= 1
    ---------------------------------------------------------------------------
    assert now >= 1_700_000 us
      report "L8 FAIL: simulation ended before full 0.5 s runs completed"
      severity failure;
    assert l8_max_dc <= 1
      report "L8 FAIL: max |delta enc_cnt| = " & integer'image(l8_max_dc) & " > 1"
      severity failure;
    assert l8_cnt_steps > 130_000
      report "L8 FAIL: insufficient encoder transitions observed (" &
             integer'image(l8_cnt_steps) & ")"
      severity failure;

    report "PASS: tb_dc_motor";
    finish;
  end process p_stim;

end architecture sim;

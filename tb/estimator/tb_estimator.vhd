library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use work.pme_pkg.all;

entity tb_estimator is
end entity tb_estimator;

architecture sim of tb_estimator is
  constant C_CLK_HALF : time := 10 ns;

  signal clk     : std_logic := '0';
  signal rst     : std_logic := '1';
  signal ce      : std_logic := '0';
  signal pos_cnt : pos_cnt_t := (others => '0');
  signal pos     : q16_t;
  signal vel     : q16_t;
  signal acc     : q16_t;
  signal valid   : std_logic;
begin

  clk <= not clk after C_CLK_HALF;

  dut : entity work.estimator
    port map (
      clk     => clk,
      rst     => rst,
      ce      => ce,
      pos_cnt => pos_cnt,
      pos     => pos,
      vel     => vel,
      acc     => acc,
      valid   => valid
    );

  p_test : process
    variable v_prev_pos : q16_t := C_Q16_ZERO;
    variable v_prev_vel : q16_t := C_Q16_ZERO;
    variable v_prev_acc : q16_t := C_Q16_ZERO;
    variable v_p_out    : q16_t;
    variable v_v_out    : q16_t;
    variable v_a_out    : q16_t;
    variable v_acc_sum  : real;
    variable v_acc_avg  : real;
    variable v_wrap_p   : pos_cnt_t;
    variable v_s5_acc   : signed(32 + C_VEL_SHIFT downto 0);
    variable v_s5_raw   : q16_t;
    variable v_s5_vel   : q16_t;

    procedure do_reset is
    begin
      if clk /= '0' then
        wait until falling_edge(clk);
      end if;
      rst     <= '1';
      ce      <= '0';
      pos_cnt <= (others => '0');
      for i in 1 to 4 loop
        wait until rising_edge(clk);
      end loop;
      wait until falling_edge(clk);
      rst        <= '0';
      v_prev_pos := C_Q16_ZERO;
      v_prev_vel := C_Q16_ZERO;
      v_prev_acc := C_Q16_ZERO;
      assert pos = C_Q16_ZERO and vel = C_Q16_ZERO and acc = C_Q16_ZERO and valid = '0'
        report "Reset outputs not zero"
        severity failure;
    end procedure do_reset;

    procedure step_ce(
      p_val           : in  pos_cnt_t;
      p_out           : out q16_t;
      v_out           : out q16_t;
      a_out           : out q16_t;
      perturb_between : in  boolean := false
    ) is
      variable v_valid_cnt : natural := 0;
      variable v_p_cap     : q16_t   := C_Q16_ZERO;
      variable v_v_cap     : q16_t   := C_Q16_ZERO;
      variable v_a_cap     : q16_t   := C_Q16_ZERO;
    begin
      -- Cycle 0: drive ce='1' and pos_cnt before rising edge
      pos_cnt <= p_val;
      ce      <= '1';
      wait until rising_edge(clk);
      wait for 1 ns;

      -- Cycle 0 output check (valid must be '0', outputs must hold previous values)
      assert valid = '0'
        report "S8: valid asserted on cycle 0 (0-cycle latency)"
        severity failure;
      assert pos = v_prev_pos and vel = v_prev_vel and acc = v_prev_acc
        report "S8: outputs changed on cycle 0 while valid='0'"
        severity failure;

      wait until falling_edge(clk);
      ce <= '0';

      -- Cycles 1..19 (total 20 clk per ce period)
      for cyc in 1 to 19 loop
        if perturb_between and cyc = 2 then
          pos_cnt <= p_val + to_signed(123456, 32);
        elsif perturb_between and cyc = 10 then
          pos_cnt <= p_val - to_signed(654321, 32);
        end if;

        wait until rising_edge(clk);
        wait for 1 ns;

        if valid = '1' then
          v_valid_cnt := v_valid_cnt + 1;
          assert cyc >= 1 and cyc <= C_EST_LAT_MAX
            report "S8: valid latency out of range (1..C_EST_LAT_MAX), got " &
                   integer'image(cyc)
            severity failure;
          v_p_cap    := pos;
          v_v_cap    := vel;
          v_a_cap    := acc;
          v_prev_pos := pos;
          v_prev_vel := vel;
          v_prev_acc := acc;
        else
          assert pos = v_prev_pos and vel = v_prev_vel and acc = v_prev_acc
            report "S8: outputs changed while valid='0' at cycle " & integer'image(cyc)
            severity failure;
        end if;

        wait until falling_edge(clk);
      end loop;

      assert v_valid_cnt = 1
        report "S8: expected exactly 1 valid pulse per ce, got " &
               integer'image(v_valid_cnt)
        severity failure;

      p_out := v_p_cap;
      v_out := v_v_cap;
      a_out := v_a_cap;
    end procedure step_ce;

  begin
    -------------------------------------------------------------------------
    -- S1: Sabit konum 1234
    -------------------------------------------------------------------------
    report "S1 start: constant position 1234";
    do_reset;
    for k in 0 to 39 loop
      step_ce(to_signed(1234, 32), v_p_out, v_v_out, v_a_out);
      assert to_integer(v_p_out) = 1234 * 16
        report "S1 pos mismatch at k=" & integer'image(k)
        severity failure;
      assert to_integer(v_v_out) = 0
        report "S1 vel non-zero at k=" & integer'image(k)
        severity failure;
      assert to_integer(v_a_out) = 0
        report "S1 acc non-zero at k=" & integer'image(k)
        severity failure;
    end loop;
    report "S1 end: PASS";

    -------------------------------------------------------------------------
    -- S2: Rampa +4 count/örnek, 300 örnek
    -------------------------------------------------------------------------
    report "S2 start: ramp +4 count/sample";
    do_reset;
    for k in 0 to 299 loop
      step_ce(to_signed(4 * k, 32), v_p_out, v_v_out, v_a_out);
      assert v_p_out = cnt_to_q16(to_signed(4 * k, 32))
        report "S2 pos mismatch at k=" & integer'image(k)
        severity failure;
      if k >= 200 then
        assert to_integer(v_v_out) = 640000
          report "S2 vel mismatch at k=" & integer'image(k) &
                 " got=" & integer'image(to_integer(v_v_out))
          severity failure;
        assert to_integer(v_a_out) = 0
          report "S2 acc non-zero at k=" & integer'image(k) &
                 " got=" & integer'image(to_integer(v_a_out))
          severity failure;
      end if;
    end loop;
    report "S2 end: PASS";

    -------------------------------------------------------------------------
    -- S3: Rampa -4 count/örnek, 300 örnek
    -------------------------------------------------------------------------
    report "S3 start: ramp -4 count/sample";
    do_reset;
    for k in 0 to 299 loop
      step_ce(to_signed(-4 * k, 32), v_p_out, v_v_out, v_a_out);
      assert v_p_out = cnt_to_q16(to_signed(-4 * k, 32))
        report "S3 pos mismatch at k=" & integer'image(k)
        severity failure;
      if k >= 200 then
        assert to_integer(v_v_out) = -640000
          report "S3 vel mismatch at k=" & integer'image(k) &
                 " got=" & integer'image(to_integer(v_v_out))
          severity failure;
        assert to_integer(v_a_out) = 0
          report "S3 acc non-zero at k=" & integer'image(k) &
                 " got=" & integer'image(to_integer(v_a_out))
          severity failure;
      end if;
    end loop;
    report "S3 end: PASS";

    -------------------------------------------------------------------------
    -- S4: Parabol p[k] = floor(k^2 / 8), k = 0..299
    -------------------------------------------------------------------------
    report "S4 start: parabola p[k] = floor(k^2 / 8)";
    do_reset;
    v_acc_sum := 0.0;
    for k in 0 to 299 loop
      step_ce(to_signed((k * k) / 8, 32), v_p_out, v_v_out, v_a_out);
      if k >= 200 then
        v_acc_sum := v_acc_sum + real(to_integer(v_a_out));
      end if;
    end loop;
    v_acc_avg := v_acc_sum / 100.0;
    assert v_acc_avg >= 4.0e8 * 0.99 and v_acc_avg <= 4.0e8 * 1.01
      report "S4 average acc out of 4.0e8 +/- 1% range: got=" &
             real'image(v_acc_avg)
      severity failure;
    report "S4 end: PASS (avg acc = " & real'image(v_acc_avg) & ")";

    -------------------------------------------------------------------------
    -- S5: Doygunluk: tek örnekte +250000 count sıçrama
    -------------------------------------------------------------------------
    report "S5 start: saturation on +250000 count step";
    do_reset;
    step_ce(to_signed(0, 32), v_p_out, v_v_out, v_a_out);
    v_s5_acc := resize(C_Q16_MAX, v_s5_acc'length);
    v_s5_vel := resize(shift_right(v_s5_acc, C_VEL_SHIFT), C_Q_WIDTH);
    step_ce(to_signed(250000, 32), v_p_out, v_v_out, v_a_out);
    assert to_integer(v_v_out) = 536870911
      report "S5 vel saturated step mismatch: got=" & integer'image(to_integer(v_v_out)) &
             " exp=536870911"
      severity failure;
    assert v_v_out = v_s5_vel
      report "S5 vel formula mismatch on step sample"
      severity failure;
    for k in 2 to 39 loop
      step_ce(to_signed(250000, 32), v_p_out, v_v_out, v_a_out);
      if k <= C_VEL_WIN then
        v_s5_raw := C_Q16_MAX;
      else
        v_s5_raw := C_Q16_ZERO;
      end if;
      v_s5_acc := v_s5_acc - shift_right(v_s5_acc, C_VEL_SHIFT) +
                  resize(v_s5_raw, v_s5_acc'length);
      v_s5_vel := resize(shift_right(v_s5_acc, C_VEL_SHIFT), C_Q_WIDTH);
      assert to_integer(v_v_out) >= 0
        report "S5 vel became negative at k=" & integer'image(k) &
               " got=" & integer'image(to_integer(v_v_out))
        severity failure;
      assert v_v_out = v_s5_vel
        report "S5 vel mismatch at k=" & integer'image(k) &
               " got=" & integer'image(to_integer(v_v_out)) &
               " exp=" & integer'image(to_integer(v_s5_vel))
        severity failure;
    end loop;
    report "S5 end: PASS";

    -------------------------------------------------------------------------
    -- S6: Sarma: p[0] = 2^31 - 400, +4/örnek, 300 örnek
    -------------------------------------------------------------------------
    report "S6 start: wraparound across 2^31 - 1";
    do_reset;
    v_wrap_p := to_signed(2147483247, 32); -- 2^31 - 400
    for k in 0 to 299 loop
      step_ce(v_wrap_p, v_p_out, v_v_out, v_a_out);
      if v_wrap_p >= 0 then
        assert v_p_out = C_Q16_MAX
          report "S6 pos not C_Q16_MAX in positive region at k=" & integer'image(k)
          severity failure;
      else
        assert v_p_out = C_Q16_MIN
          report "S6 pos not C_Q16_MIN after wrap at k=" & integer'image(k)
          severity failure;
      end if;
      if k >= 200 then
        assert to_integer(v_v_out) = 640000
          report "S6 vel mismatch at k=" & integer'image(k) &
                 " got=" & integer'image(to_integer(v_v_out))
          severity failure;
      end if;
      v_wrap_p := v_wrap_p + 4;
    end loop;
    report "S6 end: PASS";

    -------------------------------------------------------------------------
    -- S7: İlk örnek (reset sonrası pos_cnt = 5000)
    -------------------------------------------------------------------------
    report "S7 start: first sample after reset (pos_cnt = 5000)";
    do_reset;
    step_ce(to_signed(5000, 32), v_p_out, v_v_out, v_a_out);
    assert to_integer(v_p_out) = 5000 * 16
      report "S7 pos mismatch on first sample"
      severity failure;
    assert to_integer(v_v_out) = 0
      report "S7 vel non-zero on first sample"
      severity failure;
    assert to_integer(v_a_out) = 0
      report "S7 acc non-zero on first sample"
      severity failure;
    report "S7 end: PASS";

    -------------------------------------------------------------------------
    -- S8: El sıkışma ve ce anında kilitleme (ara bozma ile)
    -------------------------------------------------------------------------
    report "S8 start: handshake & input latching under pos_cnt perturbation";
    do_reset;
    for k in 0 to 299 loop
      step_ce(to_signed(4 * k, 32), v_p_out, v_v_out, v_a_out, true);
      if k >= 200 then
        assert to_integer(v_v_out) = 640000
          report "S8 vel mismatch under perturbation at k=" & integer'image(k)
          severity failure;
      end if;
    end loop;
    report "S8 end: PASS";

    report "PASS: tb_estimator";
    std.env.finish;
  end process p_test;

end architecture sim;

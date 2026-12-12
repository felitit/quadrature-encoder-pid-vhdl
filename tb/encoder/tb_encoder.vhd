library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use std.env.all;
use work.pme_pkg.all;

entity tb_encoder is
end entity tb_encoder;

architecture sim of tb_encoder is

  constant C_CLK_PERIOD  : time     := 20 ns;
  constant C_HALF_PERIOD : time     := 10 ns;
  constant C_FILT_LEN    : positive := C_ENC_FILT_LEN; -- 8
  constant C_INIT_WAIT   : positive := C_FILT_LEN + 3; -- 11

  -- Quadrature phase table (SPEC 8.4): ph 0..3 -> (A, B)
  type ab_lut_t is array (0 to 3) of std_logic_vector(1 downto 0);
  constant C_AB_LUT : ab_lut_t := (
    0 => "00",
    1 => "10",
    2 => "11",
    3 => "01"
  );

  signal clk     : std_logic := '0';
  signal rst     : std_logic := '1';
  signal a_in    : std_logic := '0';
  signal b_in    : std_logic := '0';
  signal pos_cnt : pos_cnt_t;
  signal err     : std_logic;

begin

  -- 50 MHz clock: starts at '0', toggles every 10 ns (rising edges at 10, 30, 50 ns...)
  clk <= not clk after C_HALF_PERIOD;

  dut : entity work.encoder
    generic map (
      G_FILT_LEN => C_FILT_LEN
    )
    port map (
      clk     => clk,
      rst     => rst,
      a_in    => a_in,
      b_in    => b_in,
      pos_cnt => pos_cnt,
      err     => err
    );

  p_stim : process is
    variable v_phase     : natural range 0 to 3 := 0;
    variable v_pos_base  : pos_cnt_t;
    variable v_saw_plus1 : boolean;
    variable v_err_cnt   : natural;
    variable v_prev_err  : std_logic;
    variable v_lat       : natural;
    variable v_found     : boolean;

    -- Wait n rising edges, checking err = '0' on every clock (after settle)
    procedure wait_clks_no_err(
      constant n   : in positive;
      constant tag : in string
    ) is
    begin
      for i in 1 to n loop
        wait until rising_edge(clk);
        wait for 1 ns;
        assert err = '0'
          report tag & ": unexpected err='1'"
          severity failure;
      end loop;
    end procedure wait_clks_no_err;

    -- Wait until rising_edge + 3 ns so inputs change asynchronously to clk
    procedure align_async_drive is
    begin
      wait until rising_edge(clk);
      wait for 3 ns;
    end procedure align_async_drive;

    -- Reset DUT cleanly to AB="00" and wait past blind window
    procedure do_clean_reset(constant ab : in std_logic_vector(1 downto 0) := "00") is
    begin
      align_async_drive;
      a_in <= ab(1);
      b_in <= ab(0);
      rst  <= '1';
      wait_clks_no_err(5, "reset");
      assert pos_cnt = to_signed(0, 32)
        report "reset: pos_cnt not zero"
        severity failure;
      wait for 2 ns; -- edge + 3 ns
      rst <= '0';
      wait_clks_no_err(C_INIT_WAIT + 4, "post-reset");
      assert pos_cnt = to_signed(0, 32)
        report "post-reset: pos_cnt not zero"
        severity failure;
      v_phase := 0;
    end procedure do_clean_reset;

    -- Perform n_steps quadrature steps (+1 forward or -1 backward), holding hold_clks per state
    procedure step_quad(
      constant n_steps   : in positive;
      constant dir       : in integer;
      constant hold_clks : in positive;
      constant tag       : in string
    ) is
    begin
      for s in 1 to n_steps loop
        if dir > 0 then
          v_phase := (v_phase + 1) mod 4;
        else
          v_phase := (v_phase + 3) mod 4;
        end if;
        wait for 2 ns; -- currently at edge + 1 ns -> advance to edge + 3 ns
        a_in <= C_AB_LUT(v_phase)(1);
        b_in <= C_AB_LUT(v_phase)(0);
        wait_clks_no_err(hold_clks, tag);
      end loop;
    end procedure step_quad;

    -- Inject a glitch on channel A (is_a=true) or B (is_a=false) and verify pos_cnt constant & err=0
    procedure check_glitch(
      constant is_a     : in boolean;
      constant width_c  : in positive;
      constant gap_c    : in positive;
      constant ref_pos  : in pos_cnt_t;
      constant tag      : in string
    ) is
      variable v_base : std_logic;
    begin
      if is_a then
        v_base := a_in;
      else
        v_base := b_in;
      end if;

      wait for 2 ns; -- edge + 3 ns
      if is_a then
        a_in <= not v_base;
      else
        b_in <= not v_base;
      end if;

      for i in 1 to width_c loop
        wait until rising_edge(clk);
        wait for 1 ns;
        assert pos_cnt = ref_pos
          report tag & ": pos_cnt changed during glitch"
          severity failure;
        assert err = '0'
          report tag & ": err asserted during glitch"
          severity failure;
      end loop;

      wait for 2 ns; -- edge + 3 ns
      if is_a then
        a_in <= v_base;
      else
        b_in <= v_base;
      end if;

      for i in 1 to gap_c loop
        wait until rising_edge(clk);
        wait for 1 ns;
        assert pos_cnt = ref_pos
          report tag & ": pos_cnt changed after glitch"
          severity failure;
        assert err = '0'
          report tag & ": err asserted after glitch"
          severity failure;
      end loop;
    end procedure check_glitch;

  begin
    ---------------------------------------------------------------------------
    -- E1: Reset -> pos_cnt = 0, err = 0
    ---------------------------------------------------------------------------
    a_in <= '0';
    b_in <= '0';
    rst  <= '1';
    for i in 1 to 5 loop
      wait until rising_edge(clk);
      wait for 1 ns;
      assert pos_cnt = to_signed(0, 32)
        report "E1: pos_cnt /= 0 during rst"
        severity failure;
      assert err = '0'
        report "E1: err /= 0 during rst"
        severity failure;
    end loop;
    wait for 2 ns; -- edge + 3 ns
    rst <= '0';
    wait_clks_no_err(C_INIT_WAIT + 4, "E1");
    assert pos_cnt = to_signed(0, 32)
      report "E1: pos_cnt /= 0 after rst"
      severity failure;

    ---------------------------------------------------------------------------
    -- E2: 1000 forward steps (20 clk/state), then 1000 backward steps
    ---------------------------------------------------------------------------
    step_quad(1000, +1, 20, "E2_fwd");
    wait_clks_no_err(C_INIT_WAIT + 5, "E2_fwd_settle");
    assert pos_cnt = to_signed(1000, 32)
      report "E2: forward count mismatch, got " & integer'image(to_integer(pos_cnt))
      severity failure;

    step_quad(1000, -1, 20, "E2_bwd");
    wait_clks_no_err(C_INIT_WAIT + 5, "E2_bwd_settle");
    assert pos_cnt = to_signed(0, 32)
      report "E2: backward return to 0 mismatch, got " & integer'image(to_integer(pos_cnt))
      severity failure;

    ---------------------------------------------------------------------------
    -- E3: Max speed: 4096 forward steps at G_FILT_LEN + 3 = 11 clk/state
    ---------------------------------------------------------------------------
    do_clean_reset("00");
    step_quad(4096, +1, C_FILT_LEN + 3, "E3_max_rate");
    wait_clks_no_err(C_INIT_WAIT + 5, "E3_settle");
    assert pos_cnt = to_signed(4096, 32)
      report "E3: 4096 max-rate count mismatch, got " & integer'image(to_integer(pos_cnt))
      severity failure;

    ---------------------------------------------------------------------------
    -- E4: Glitches 1..7 clk on A then B, >= 16 clk apart -> pos_cnt unchanged, err = 0
    ---------------------------------------------------------------------------
    do_clean_reset("00");
    v_pos_base := pos_cnt;
    for w in 1 to C_FILT_LEN - 1 loop
      check_glitch(true, w, 20, v_pos_base, "E4_A_w" & integer'image(w));
    end loop;
    for w in 1 to C_FILT_LEN - 1 loop
      check_glitch(false, w, 20, v_pos_base, "E4_B_w" & integer'image(w));
    end loop;

    ---------------------------------------------------------------------------
    -- E5: Single 9-clk pulse on A -> pos_cnt +1 then back to old value (net 0), err = 0
    ---------------------------------------------------------------------------
    v_pos_base  := pos_cnt;
    v_saw_plus1 := false;

    wait for 2 ns; -- edge + 3 ns
    a_in <= '1';
    for i in 1 to C_FILT_LEN + 1 loop -- 9 clks
      wait until rising_edge(clk);
      wait for 1 ns;
      assert err = '0'
        report "E5: unexpected err during 9-clk pulse"
        severity failure;
      if pos_cnt = v_pos_base + 1 then
        v_saw_plus1 := true;
      else
        assert pos_cnt = v_pos_base
          report "E5: unexpected pos_cnt value during pulse"
          severity failure;
      end if;
    end loop;

    wait for 2 ns; -- edge + 3 ns
    a_in <= '0';
    for i in 1 to 30 loop
      wait until rising_edge(clk);
      wait for 1 ns;
      assert err = '0'
        report "E5: unexpected err after 9-clk pulse"
        severity failure;
      if pos_cnt = v_pos_base + 1 then
        v_saw_plus1 := true;
      else
        assert pos_cnt = v_pos_base
          report "E5: unexpected pos_cnt value after pulse"
          severity failure;
      end if;
    end loop;

    assert v_saw_plus1
      report "E5: 9-clk pulse did not register +1"
      severity failure;
    assert pos_cnt = v_pos_base
      report "E5: pos_cnt did not return to net 0"
      severity failure;

    ---------------------------------------------------------------------------
    -- E6: Invalid simultaneous 00 -> 11, hold 50 clk -> err exactly once (1 clk), pos_cnt unchanged
    ---------------------------------------------------------------------------
    v_pos_base := pos_cnt;
    v_err_cnt  := 0;
    v_prev_err := '0';

    wait for 2 ns; -- edge + 3 ns
    a_in <= '1';
    b_in <= '1';

    for i in 1 to 50 loop
      wait until rising_edge(clk);
      wait for 1 ns;
      assert pos_cnt = v_pos_base
        report "E6: pos_cnt changed on invalid transition"
        severity failure;
      if err = '1' then
        assert v_prev_err = '0'
          report "E6: err pulse wider than 1 clk"
          severity failure;
        v_err_cnt := v_err_cnt + 1;
      end if;
      v_prev_err := err;
    end loop;

    assert v_err_cnt = 1
      report "E6: expected err_cnt = 1, got " & integer'image(v_err_cnt)
      severity failure;

    ---------------------------------------------------------------------------
    -- E7: Latency of single forward step: G_FILT_LEN + 2 <= lat <= G_FILT_LEN + 3 (10..11 clk)
    ---------------------------------------------------------------------------
    do_clean_reset("00");
    wait for 2 ns; -- edge + 3 ns
    a_in <= '1';

    v_found := false;
    v_lat   := 0;
    for i in 1 to C_FILT_LEN + 5 loop
      wait until rising_edge(clk);
      wait for 1 ns;
      assert err = '0'
        report "E7: unexpected err"
        severity failure;
      if not v_found then
        if pos_cnt = to_signed(1, 32) then
          v_found := true;
          v_lat   := i;
        else
          assert pos_cnt = to_signed(0, 32)
            report "E7: unexpected pos_cnt before step"
            severity failure;
        end if;
      else
        assert pos_cnt = to_signed(1, 32)
          report "E7: pos_cnt changed after step"
          severity failure;
      end if;
    end loop;

    assert v_found
      report "E7: pos_cnt did not increment to 1"
      severity failure;
    assert v_lat >= C_FILT_LEN + 2
      report "E7: latency " & integer'image(v_lat) & " < G_FILT_LEN + 2 (too early)"
      severity failure;
    assert v_lat <= C_FILT_LEN + 3
      report "E7: latency " & integer'image(v_lat) & " > G_FILT_LEN + 3"
      severity failure;

    ---------------------------------------------------------------------------
    -- E8: Reset asserted with AB=11, release rst, keep AB=11 -> first 11+ clk pos_cnt=0, err=0
    ---------------------------------------------------------------------------
    align_async_drive;
    a_in <= '1';
    b_in <= '1';
    rst  <= '1';
    for i in 1 to 5 loop
      wait until rising_edge(clk);
      wait for 1 ns;
      assert pos_cnt = to_signed(0, 32) and err = '0'
        report "E8: non-zero output during reset"
        severity failure;
    end loop;

    wait for 2 ns; -- edge + 3 ns
    rst <= '0';
    for i in 1 to 40 loop
      wait until rising_edge(clk);
      wait for 1 ns;
      assert pos_cnt = to_signed(0, 32)
        report "E8: pos_cnt /= 0 at cycle " & integer'image(i)
        severity failure;
      assert err = '0'
        report "E8: err /= 0 at cycle " & integer'image(i)
        severity failure;
    end loop;

    ---------------------------------------------------------------------------
    -- E9: Negative count wrap: 3 backward steps from 0 -> -3 exact
    ---------------------------------------------------------------------------
    do_clean_reset("00");
    step_quad(3, -1, 20, "E9_neg");
    wait_clks_no_err(C_INIT_WAIT + 5, "E9_settle");
    assert pos_cnt = to_signed(-3, 32)
      report "E9: expected -3, got " & integer'image(to_integer(pos_cnt))
      severity failure;

    report "PASS: tb_encoder";
    finish;
  end process p_stim;

end architecture sim;

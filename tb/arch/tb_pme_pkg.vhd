library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use work.pme_pkg.all;

entity tb_pme_pkg is
end entity tb_pme_pkg;

architecture sim of tb_pme_pkg is
begin
  p_test : process
    constant C_NEG_2_31 : q16_t := to_signed(-2147483647 - 1, 32); -- -2^31 = 0x80000000

    variable v_x8    : signed(7 downto 0);
    variable v_x40   : signed(39 downto 0);
    variable v_r25   : signed(24 downto 0);
    variable v_x1    : signed(0 downto 0);
    variable v_x3    : signed(2 downto 0);
    variable v_x64   : signed(63 downto 0);
    variable v_x82   : signed(81 downto 0);
    variable v_r51   : signed(50 downto 0);
    variable v_x128  : signed(127 downto 0);
    variable v_r65   : signed(64 downto 0);
    variable v_asc   : signed(0 to 7);
    variable v_q     : q16_t;

    constant C_EXP_POS_2_31_33 : signed(32 downto 0) := (31 => '1', others => '0'); -- +2^31
    constant C_EXP_NEG_2_31_33 : signed(32 downto 0) := (32 => '1', 31 => '1', others => '0'); -- -2^31
    constant C_EXP_POS_2_62_64 : signed(63 downto 0) := (62 => '1', others => '0'); -- +2^62
    constant C_EXP_NEG_2_62_64 : signed(63 downto 0) := (63 => '1', 62 => '1', others => '0'); -- -2^62

    procedure chk_q16(got, exp : q16_t; msg : string) is
    begin
      assert got = exp
        report msg & " got=" & integer'image(to_integer(got)) &
               " exp=" & integer'image(to_integer(exp))
        severity failure;
      assert got /= C_NEG_2_31
        report msg & " symmetric saturation violated (-2^31 returned)"
        severity failure;
    end procedure chk_q16;
  begin
    -------------------------------------------------------------------------
    -- A1: Sabitler ve türetmeler
    -------------------------------------------------------------------------
    assert C_CLK_HZ = 50_000_000 severity failure;
    assert C_CTRL_HZ = 10_000 severity failure;
    assert C_CTRL_DIV = 5000 severity failure;
    assert C_ENC_PPR = 1024 severity failure;
    assert C_COUNTS_PER_REV = 4096 severity failure;
    assert C_ENC_FILT_LEN = 8 severity failure;
    assert C_ENC_INIT_CYCLES = 11 severity failure;
    assert C_Q_WIDTH = 32 severity failure;
    assert C_Q_FRAC = 16 severity failure;
    assert C_Q_ONE_RAW = 65536 severity failure;
    assert C_Q16_MAX_RAW = 2147483647 severity failure;
    assert C_CNT_SHIFT = 4 severity failure;

    assert C_Q16_ZERO = to_signed(0, 32) severity failure;
    assert C_Q16_ONE  = to_signed(65536, 32) severity failure;
    assert C_Q16_MAX  = to_signed(2147483647, 32) severity failure;
    assert C_Q16_MIN  = to_signed(-2147483647, 32) severity failure;

    assert C_MODE_OFF = "00" severity failure;
    assert C_MODE_POS = "01" severity failure;
    assert C_MODE_VEL = "10" severity failure;
    assert C_MODE_ACC = "11" severity failure;

    assert C_VEL_WIN = 16 severity failure;
    assert C_VEL_SCALE = 10000 severity failure;
    assert C_VEL_SHIFT = 2 severity failure;
    assert C_ACC_WIN = 16 severity failure;
    assert C_ACC_SCALE = 625 severity failure;
    assert C_ACC_SHIFT = 3 severity failure;
    assert C_EST_LAT_MAX = 8 severity failure;

    assert C_VEL_SCALE * C_VEL_WIN * C_COUNTS_PER_REV = C_CTRL_HZ * C_Q_ONE_RAW
      report "A1: C_VEL_SCALE derivation mismatch" severity failure;
    assert C_ACC_SCALE * C_ACC_WIN = C_CTRL_HZ
      report "A1: C_ACC_SCALE derivation mismatch" severity failure;
    assert (2 ** C_CNT_SHIFT) * C_COUNTS_PER_REV = C_Q_ONE_RAW
      report "A1: C_CNT_SHIFT derivation mismatch" severity failure;

    assert C_PID_LAT_MAX = 8 severity failure;
    assert C_U_MAX = 65536 severity failure;
    assert C_I_MAX = 65536 severity failure;
    assert C_PID_I_FRAC = 48 severity failure;
    assert C_PID_I_W = 80 severity failure;
    assert C_PID_D_W = 66 severity failure;
    assert C_PID_SUM_W = 82 severity failure;

    assert C_GAINS_ZERO.kp = 0 and C_GAINS_ZERO.ki_ts = 0 and C_GAINS_ZERO.kd_fs = 0 severity failure;
    assert C_GAINS_POS.kp = 131072 and C_GAINS_POS.ki_ts = 0 and C_GAINS_POS.kd_fs = 58982400 severity failure;
    assert C_POS_KI_SHIFT = 4 and C_POS_DFILT_SHIFT = 3 severity failure;
    assert C_GAINS_VEL.kp = 12255 and C_GAINS_VEL.ki_ts = 524 and C_GAINS_VEL.kd_fs = 0 severity failure;
    assert C_VEL_KI_SHIFT = 4 and C_VEL_DFILT_SHIFT = 0 severity failure;
    assert C_GAINS_ACC.kp = 13 and C_GAINS_ACC.ki_ts = 839 and C_GAINS_ACC.kd_fs = 0 severity failure;
    assert C_ACC_KI_SHIFT = 8 and C_ACC_DFILT_SHIFT = 0 severity failure;

    -------------------------------------------------------------------------
    -- A2: round_shift (§6.4 tablosu + genişlik + n=0 + geniş girişler)
    -------------------------------------------------------------------------
    -- 1) +0.49998 (0x7FFF / 2^16) -> 0
    v_x40 := to_signed(16#7FFF#, 40);
    assert round_shift(v_x40, 16)'length = 25 severity failure;
    v_r25 := round_shift(v_x40, 16);
    assert to_integer(v_r25) = 0 severity failure;

    -- 2) +0.5 -> 1
    assert to_integer(round_shift(to_signed(16#8000#, 40), 16)) = 1 severity failure;
    -- 3) +1.5 -> 2
    assert to_integer(round_shift(to_signed(16#18000#, 40), 16)) = 2 severity failure;
    -- 4) +2.5 -> 3
    assert to_integer(round_shift(to_signed(16#28000#, 40), 16)) = 3 severity failure;
    -- 5) -0.5 -> 0
    assert to_integer(round_shift(to_signed(-16#8000#, 40), 16)) = 0 severity failure;
    -- 6) -0.50002 -> -1
    assert to_integer(round_shift(to_signed(-16#8001#, 40), 16)) = -1 severity failure;
    -- 7) -1.5 -> -1
    assert to_integer(round_shift(to_signed(-16#18000#, 40), 16)) = -1 severity failure;
    -- 8) -2.5 -> -2
    assert to_integer(round_shift(to_signed(-16#28000#, 40), 16)) = -2 severity failure;
    -- 9) -2.6 -> -3
    assert to_integer(round_shift(to_signed(-170394, 40), 16)) = -3 severity failure;

    -- n = 0 -> resize(x, x'length + 1)
    assert round_shift(C_NEG_2_31, 0)'length = 33 severity failure;
    assert round_shift(C_NEG_2_31, 0) = resize(C_NEG_2_31, 33) severity failure;
    assert to_integer(round_shift(to_signed(12345, 32), 0)) = 12345 severity failure;

    -- 82-bit PID shift by 32 -> 51-bit result (2^31 half-step test)
    v_x82 := (others => '0');
    v_x82(31) := '1'; -- +0.5 * 2^32
    assert round_shift(v_x82, 32)'length = 51 severity failure;
    v_r51 := round_shift(v_x82, 32);
    assert to_integer(v_r51) = 1 severity failure;

    -- 128-bit input shifted by 64 -> 65-bit result
    v_x128 := (others => '0');
    v_x128(64) := '1';
    v_x128(63) := '1'; -- +1.5 * 2^64
    assert round_shift(v_x128, 64)'length = 65 severity failure;
    v_r65 := round_shift(v_x128, 64);
    assert to_integer(v_r65) = 2 severity failure;

    -- 8-bit boundary tests: +127 and -128 with n=1 and n=7 (n = x'length - 1)
    v_x8 := to_signed(127, 8);
    assert round_shift(v_x8, 1)'length = 8 severity failure;
    assert to_integer(round_shift(v_x8, 1)) = 64 severity failure;    -- floor((127 + 1)/2) = +64
    assert round_shift(v_x8, 7)'length = 2 severity failure;
    assert to_integer(round_shift(v_x8, 7)) = 1 severity failure;     -- floor((127 + 64)/128) = +1

    v_x8 := to_signed(-128, 8);
    assert round_shift(v_x8, 1)'length = 8 severity failure;
    assert to_integer(round_shift(v_x8, 1)) = -64 severity failure;   -- floor((-128 + 1)/2) = -64
    assert round_shift(v_x8, 7)'length = 2 severity failure;
    assert to_integer(round_shift(v_x8, 7)) = -1 severity failure;    -- floor((-128 + 64)/128) = -1

    -- 32-bit extremes without overflow (including +2^15 requiring 17 bits at n=16)
    assert round_shift(C_Q16_MAX, 1)'length = 32 severity failure;
    assert to_integer(round_shift(C_Q16_MAX, 1)) = 1073741824 severity failure;   -- (2^31 - 1 + 1)/2 = 2^30
    assert round_shift(C_Q16_MAX, 16)'length = 17 severity failure;
    assert to_integer(round_shift(C_Q16_MAX, 16)) = 32768 severity failure;       -- floor((2^31 - 1 + 2^15)/2^16) = +32768
    assert round_shift(C_Q16_MAX, 31)'length = 2 severity failure;
    assert to_integer(round_shift(C_Q16_MAX, 31)) = 1 severity failure;           -- floor((2^31 - 1 + 2^30)/2^31) = +1

    assert round_shift(C_NEG_2_31, 1)'length = 32 severity failure;
    assert to_integer(round_shift(C_NEG_2_31, 1)) = -1073741824 severity failure; -- floor((-2^31 + 1)/2) = -2^30
    assert round_shift(C_NEG_2_31, 16)'length = 17 severity failure;
    assert to_integer(round_shift(C_NEG_2_31, 16)) = -32768 severity failure;     -- floor((-2^31 + 2^15)/2^16) = -32768
    assert round_shift(C_NEG_2_31, 31)'length = 2 severity failure;
    assert to_integer(round_shift(C_NEG_2_31, 31)) = -1 severity failure;         -- floor((-2^31 + 2^30)/2^31) = -1

    -- 64-bit extremes without overflow
    v_x64 := (63 => '0', others => '1'); -- +(2^63 - 1)
    assert round_shift(v_x64, 1)'length = 64 severity failure;
    assert round_shift(v_x64, 1) = C_EXP_POS_2_62_64 severity failure;
    assert round_shift(v_x64, 32)'length = 33 severity failure;
    assert round_shift(v_x64, 32) = C_EXP_POS_2_31_33 severity failure;
    assert round_shift(v_x64, 63)'length = 2 severity failure;
    assert to_integer(round_shift(v_x64, 63)) = 1 severity failure;

    v_x64 := (63 => '1', others => '0'); -- -2^63
    assert round_shift(v_x64, 1)'length = 64 severity failure;
    assert round_shift(v_x64, 1) = C_EXP_NEG_2_62_64 severity failure;
    assert round_shift(v_x64, 32)'length = 33 severity failure;
    assert round_shift(v_x64, 32) = C_EXP_NEG_2_31_33 severity failure;
    assert round_shift(v_x64, 63)'length = 2 severity failure;
    assert to_integer(round_shift(v_x64, 63)) = -1 severity failure;

    -------------------------------------------------------------------------
    -- A3: q16_mul, q16_add, q16_sub (§6.4 örnekleri)
    -------------------------------------------------------------------------
    chk_q16(q16_mul(to_signed(16#00018000#, 32), to_signed(16#00020000#, 32)),
            to_signed(16#00030000#, 32), "A3 mul 1.5*2.0");
    chk_q16(q16_mul(to_signed(-16#00018000#, 32), to_signed(16#00020000#, 32)),
            to_signed(-16#00030000#, 32), "A3 mul -1.5*2.0");
    chk_q16(q16_mul(to_signed(1, 32), to_signed(16#8000#, 32)),
            to_signed(1, 32), "A3 mul 1LSB*0.5");
    chk_q16(q16_mul(to_signed(-1, 32), to_signed(16#8000#, 32)),
            to_signed(0, 32), "A3 mul -1LSB*0.5");
    chk_q16(q16_mul(to_signed(-1, 32), to_signed(16#C000#, 32)),
            to_signed(-1, 32), "A3 mul -1LSB*0.75");
    chk_q16(q16_mul(q16_from_int(200), q16_from_int(200)),
            C_Q16_MAX, "A3 mul 200*200");
    chk_q16(q16_mul(q16_from_int(-200), q16_from_int(200)),
            C_Q16_MIN, "A3 mul -200*200");

    chk_q16(q16_add(to_signed(16#7FFF0000#, 32), to_signed(16#00020000#, 32)),
            C_Q16_MAX, "A3 add sat max");
    chk_q16(q16_sub(C_Q16_MIN, to_signed(1, 32)),
            C_Q16_MIN, "A3 sub sat min");
    chk_q16(q16_sub(q16_from_int(32767), q16_from_int(-32767)),
            C_Q16_MAX, "A3 sub 32767 - (-32767)");

    -------------------------------------------------------------------------
    -- A4: cnt_to_q16, q16_from_int, clamp_q16, sat_q16
    -------------------------------------------------------------------------
    chk_q16(cnt_to_q16(to_signed(4096, 32)), to_signed(16#00010000#, 32), "A4 cnt +4096");
    chk_q16(cnt_to_q16(to_signed(-4096, 32)), to_signed(-16#00010000#, 32), "A4 cnt -4096");
    chk_q16(cnt_to_q16(to_signed(134217727, 32)), to_signed(16#7FFFFFF0#, 32), "A4 cnt 2^27-1");
    chk_q16(cnt_to_q16(to_signed(134217728, 32)), C_Q16_MAX, "A4 cnt +2^27");
    chk_q16(cnt_to_q16(to_signed(-134217728, 32)), C_Q16_MIN, "A4 cnt -2^27");

    chk_q16(q16_from_int(20), to_signed(20 * 65536, 32), "A4 from_int 20");
    chk_q16(q16_from_int(32767), to_signed(16#7FFF0000#, 32), "A4 from_int +32767");
    chk_q16(q16_from_int(-32767), to_signed(-16#7FFF0000#, 32), "A4 from_int -32767");
    chk_q16(q16_from_int(32768), C_Q16_MAX, "A4 from_int +32768");
    chk_q16(q16_from_int(-32768), C_Q16_MIN, "A4 from_int -32768");
    chk_q16(q16_from_int(-40000), C_Q16_MIN, "A4 from_int -40000");
    chk_q16(q16_from_int(40000), C_Q16_MAX, "A4 from_int +40000");

    chk_q16(clamp_q16(to_signed(70000, 32), 65536), to_signed(65536, 32), "A4 clamp 70000");
    v_x3 := to_signed(-4, 3);
    chk_q16(clamp_q16(v_x3, 2), to_signed(-2, 32), "A4 clamp -4 (3b) lim 2");

    -- 1-bit and 128-bit clamp_q16 / sat_q16
    v_x1 := "1"; -- -1 in 1-bit signed
    chk_q16(sat_q16(v_x1), to_signed(-1, 32), "A4 sat 1-bit (-1)");
    v_x1 := "0";
    chk_q16(clamp_q16(v_x1, 0), C_Q16_ZERO, "A4 clamp 1-bit (0) lim 0");

    v_x128 := (others => '0');
    v_x128(127) := '1'; -- -2^127
    chk_q16(sat_q16(v_x128), C_Q16_MIN, "A4 sat 128-bit min");
    v_x128 := (127 => '0', others => '1'); -- +(2^127 - 1)
    chk_q16(sat_q16(v_x128), C_Q16_MAX, "A4 sat 128-bit max");

    -------------------------------------------------------------------------
    -- A5: ceil_log2
    -------------------------------------------------------------------------
    assert ceil_log2(1) = 0 severity failure;
    assert ceil_log2(2) = 1 severity failure;
    assert ceil_log2(16) = 4 severity failure;
    assert ceil_log2(17) = 5 severity failure;
    assert ceil_log2(2147483647) = 31 severity failure;

    -------------------------------------------------------------------------
    -- A6: Simetrik doygunluk ve -2^31 giriş testi
    -------------------------------------------------------------------------
    chk_q16(sat_q16(C_NEG_2_31), C_Q16_MIN, "A6 sat(-2^31)");
    chk_q16(clamp_q16(C_NEG_2_31, C_Q16_MAX_RAW), C_Q16_MIN, "A6 clamp(-2^31, MAX)");
    chk_q16(q16_add(C_NEG_2_31, C_Q16_ZERO), C_Q16_MIN, "A6 add(-2^31, 0)");
    chk_q16(q16_add(C_NEG_2_31, C_NEG_2_31), C_Q16_MIN, "A6 add(-2^31, -2^31)");
    chk_q16(q16_sub(C_NEG_2_31, C_Q16_ZERO), C_Q16_MIN, "A6 sub(-2^31, 0)");
    chk_q16(q16_sub(C_Q16_ZERO, C_NEG_2_31), C_Q16_MAX, "A6 sub(0, -2^31)");
    chk_q16(q16_mul(C_NEG_2_31, C_Q16_ONE), C_Q16_MIN, "A6 mul(-2^31, 1.0)");
    chk_q16(q16_mul(C_NEG_2_31, C_NEG_2_31), C_Q16_MAX, "A6 mul(-2^31, -2^31)");
    chk_q16(q16_from_int(-2147483647 - 1), C_Q16_MIN, "A6 from_int(-2^31)");
    chk_q16(cnt_to_q16(C_NEG_2_31), C_Q16_MIN, "A6 cnt_to_q16(-2^31)");

    -- Check non-downto input bounds for clamp_q16 / round_shift
    v_asc := to_signed(-50, 8);
    v_q := clamp_q16(v_asc, 30);
    chk_q16(v_q, to_signed(-30, 32), "A6 ascending signed range");
    assert to_integer(round_shift(v_asc, 2)) = -12 severity failure; -- (-50 + 2)/4 = -12

    report "PASS: tb_pme_pkg";
    std.env.finish;
  end process p_test;
end architecture sim;

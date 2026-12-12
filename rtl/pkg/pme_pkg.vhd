library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

package pme_pkg is

  ---------------------------------------------------------------------------
  -- Saat ve örnekleme
  ---------------------------------------------------------------------------
  constant C_CLK_HZ          : positive := 50_000_000;
  constant C_CTRL_HZ         : positive := 10_000;
  constant C_CTRL_DIV        : positive := C_CLK_HZ / C_CTRL_HZ;        -- 5000

  ---------------------------------------------------------------------------
  -- Encoder
  ---------------------------------------------------------------------------
  constant C_ENC_PPR         : positive := 1024;
  constant C_COUNTS_PER_REV  : positive := 4 * C_ENC_PPR;               -- 4096
  constant C_ENC_FILT_LEN    : positive := 8;
  constant C_ENC_INIT_CYCLES : positive := C_ENC_FILT_LEN + 3;          -- 11

  ---------------------------------------------------------------------------
  -- Sabit nokta Q16.16
  ---------------------------------------------------------------------------
  constant C_Q_WIDTH         : positive := 32;
  constant C_Q_FRAC          : natural  := 16;
  constant C_Q_ONE_RAW       : positive := 2**C_Q_FRAC;                 -- 65536
  constant C_Q16_MAX_RAW     : natural  := 2147483647;                  -- 2**31-1
  constant C_CNT_SHIFT       : natural  := 4;  -- log2(C_Q_ONE_RAW / C_COUNTS_PER_REV)

  subtype q16_t     is signed(C_Q_WIDTH - 1 downto 0);
  subtype pos_cnt_t is signed(31 downto 0);
  subtype mode_t    is std_logic_vector(1 downto 0);

  constant C_Q16_ZERO : q16_t := (others => '0');
  constant C_Q16_ONE  : q16_t := to_signed(C_Q_ONE_RAW, C_Q_WIDTH);
  constant C_Q16_MAX  : q16_t := to_signed(C_Q16_MAX_RAW, C_Q_WIDTH);
  constant C_Q16_MIN  : q16_t := to_signed(-C_Q16_MAX_RAW, C_Q_WIDTH);

  ---------------------------------------------------------------------------
  -- Mod kodları
  ---------------------------------------------------------------------------
  constant C_MODE_OFF : mode_t := "00";
  constant C_MODE_POS : mode_t := "01";
  constant C_MODE_VEL : mode_t := "10";
  constant C_MODE_ACC : mode_t := "11";

  ---------------------------------------------------------------------------
  -- Kestirim (hız / ivme)
  ---------------------------------------------------------------------------
  constant C_VEL_WIN     : positive := 16;
  constant C_VEL_SCALE   : positive :=
    (C_CTRL_HZ * C_Q_ONE_RAW) / (C_VEL_WIN * C_COUNTS_PER_REV);         -- 10000
  constant C_VEL_SHIFT   : natural  := 2;
  constant C_ACC_WIN     : positive := 16;
  constant C_ACC_SCALE   : positive := C_CTRL_HZ / C_ACC_WIN;           -- 625
  constant C_ACC_SHIFT   : natural  := 3;
  constant C_EST_LAT_MAX : positive := 8;

  ---------------------------------------------------------------------------
  -- PID
  ---------------------------------------------------------------------------
  constant C_PID_LAT_MAX : positive := 8;
  constant C_U_MAX       : positive := C_Q_ONE_RAW;   -- 1.0  (= 12 V)
  constant C_I_MAX       : positive := C_Q_ONE_RAW;   -- 1.0
  constant C_PID_I_FRAC  : natural  := 48;            -- integratör Q32.48
  constant C_PID_I_W     : positive := 80;
  constant C_PID_D_W     : positive := 66;            -- D durumu Q34.32
  constant C_PID_SUM_W   : positive := 82;            -- toplam Q34.48

  type pid_gains_t is record
    kp    : q16_t;   -- Kp                     [u / birim hata]
    ki_ts : q16_t;   -- Ki*Ts*2**G_KI_SHIFT    [u / (birim hata * örnek)]
    kd_fs : q16_t;   -- Kd/Ts                  [u / (birim ölçüm farkı)]
  end record;

  constant C_GAINS_ZERO : pid_gains_t :=
    (kp => C_Q16_ZERO, ki_ts => C_Q16_ZERO, kd_fs => C_Q16_ZERO);

  -- Konum: Kp=2.0, Ki=0, Kd=0.09 s
  constant C_GAINS_POS : pid_gains_t :=
    (kp => to_signed(131072, 32), ki_ts => to_signed(0, 32), kd_fs => to_signed(58982400, 32));
  constant C_POS_KI_SHIFT    : natural := 4;
  constant C_POS_DFILT_SHIFT : natural := 3;

  -- Hız: Kp=0.187, Ki=5.0 1/s, Kd=0
  constant C_GAINS_VEL : pid_gains_t :=
    (kp => to_signed(12255, 32), ki_ts => to_signed(524, 32), kd_fs => to_signed(0, 32));
  constant C_VEL_KI_SHIFT    : natural := 4;
  constant C_VEL_DFILT_SHIFT : natural := 0;

  -- İvme: Kp=0.0002, Ki=0.5 1/s, Kd=0
  constant C_GAINS_ACC : pid_gains_t :=
    (kp => to_signed(13, 32), ki_ts => to_signed(839, 32), kd_fs => to_signed(0, 32));
  constant C_ACC_KI_SHIFT    : natural := 8;
  constant C_ACC_DFILT_SHIFT : natural := 0;

  -- Birlikte çalışma (SPEC §12): üç PID aynı anda, çıkışlar toplanır.
  -- Konum: Kp=4.0, Ki=Kd=0 (sönümü hız ve ivme PID'leri sağlar); hız/ivme tek başına modla aynı.
  constant C_GAINS_ALL_POS : pid_gains_t :=
    (kp => to_signed(262144, 32), ki_ts => to_signed(0, 32), kd_fs => to_signed(0, 32));
  constant C_GAINS_ALL_VEL : pid_gains_t := C_GAINS_VEL;
  constant C_GAINS_ALL_ACC : pid_gains_t := C_GAINS_ACC;

  ---------------------------------------------------------------------------
  -- Fonksiyonlar (gövde: rtl/pkg/pme_pkg.vhd package body)
  ---------------------------------------------------------------------------
  function ceil_log2    (n : positive) return natural;
  function sat_q16      (x : signed) return q16_t;
  function clamp_q16    (x : signed; lim : natural) return q16_t;
  function round_shift  (x : signed; n : natural) return signed;
  function q16_mul      (a, b : q16_t) return q16_t;
  function q16_add      (a, b : q16_t) return q16_t;
  function q16_sub      (a, b : q16_t) return q16_t;
  function q16_from_int (n : integer) return q16_t;
  function cnt_to_q16   (c : pos_cnt_t) return q16_t;

end package pme_pkg;

package body pme_pkg is

  function max_int(a, b : integer) return integer is
  begin
    if a > b then
      return a;
    else
      return b;
    end if;
  end function max_int;

  function ceil_log2(n : positive) return natural is
    variable v_tmp : natural := n - 1;
    variable v_res : natural := 0;
  begin
    while v_tmp > 0 loop
      v_tmp := v_tmp / 2;
      v_res := v_res + 1;
    end loop;
    return v_res;
  end function ceil_log2;

  function clamp_q16(x : signed; lim : natural) return q16_t is
    constant C_CMP_W : positive := max_int(x'length, 33) + 1;
    variable v_x     : signed(C_CMP_W - 1 downto 0);
    variable v_hi    : signed(C_CMP_W - 1 downto 0);
    variable v_lo    : signed(C_CMP_W - 1 downto 0);
  begin
    v_x  := resize(x, C_CMP_W);
    v_hi := resize(to_signed(lim, 33), C_CMP_W);
    v_lo := resize(-to_signed(lim, 33), C_CMP_W);

    if v_x > v_hi then
      return resize(v_hi, C_Q_WIDTH);
    elsif v_x < v_lo then
      return resize(v_lo, C_Q_WIDTH);
    else
      return resize(v_x, C_Q_WIDTH);
    end if;
  end function clamp_q16;

  function sat_q16(x : signed) return q16_t is
  begin
    return clamp_q16(x, C_Q16_MAX_RAW);
  end function sat_q16;

  function round_shift(x : signed; n : natural) return signed is
    constant C_IN_W  : positive := x'length;
    constant C_EXT_W : positive := C_IN_W + 1;
    variable v_ext   : signed(C_EXT_W - 1 downto 0);
    variable v_half  : signed(C_EXT_W - 1 downto 0);
    variable v_sum   : signed(C_EXT_W - 1 downto 0);
    variable v_sh    : signed(C_EXT_W - 1 downto 0);
  begin
    assert n < C_IN_W
      report "round_shift: shift n must be < x'length"
      severity failure;

    if n = 0 then
      return resize(x, C_IN_W + 1);
    end if;

    v_ext        := resize(x, C_EXT_W);
    v_half       := (others => '0');
    v_half(n - 1) := '1';
    v_sum        := v_ext + v_half;
    v_sh         := shift_right(v_sum, n);
    return resize(v_sh, C_IN_W - n + 1);
  end function round_shift;

  function q16_mul(a, b : q16_t) return q16_t is
  begin
    return sat_q16(round_shift(a * b, C_Q_FRAC));
  end function q16_mul;

  function q16_add(a, b : q16_t) return q16_t is
    variable v_sum : signed(C_Q_WIDTH downto 0);
  begin
    v_sum := resize(a, C_Q_WIDTH + 1) + resize(b, C_Q_WIDTH + 1);
    return sat_q16(v_sum);
  end function q16_add;

  function q16_sub(a, b : q16_t) return q16_t is
    variable v_diff : signed(C_Q_WIDTH downto 0);
  begin
    v_diff := resize(a, C_Q_WIDTH + 1) - resize(b, C_Q_WIDTH + 1);
    return sat_q16(v_diff);
  end function q16_sub;

  function q16_from_int(n : integer) return q16_t is
    variable v_wide : signed(C_Q_WIDTH + C_Q_FRAC - 1 downto 0);
  begin
    v_wide := shift_left(resize(to_signed(n, C_Q_WIDTH), C_Q_WIDTH + C_Q_FRAC), C_Q_FRAC);
    return sat_q16(v_wide);
  end function q16_from_int;

  function cnt_to_q16(c : pos_cnt_t) return q16_t is
    variable v_wide : signed(C_Q_WIDTH + C_CNT_SHIFT - 1 downto 0);
  begin
    v_wide := shift_left(resize(c, C_Q_WIDTH + C_CNT_SHIFT), C_CNT_SHIFT);
    return sat_q16(v_wide);
  end function cnt_to_q16;

end package body pme_pkg;

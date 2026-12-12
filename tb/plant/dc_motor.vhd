library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use work.pme_pkg.all;

entity dc_motor is
  generic (
    G_J        : real := 1.25e-4;   -- kg*m^2
    G_B        : real := 1.0e-5;    -- N*m*s/rad
    G_KT       : real := 0.035;     -- N*m/A
    G_KE       : real := 0.035;     -- V*s/rad
    G_R        : real := 1.0;       -- ohm
    G_L        : real := 0.5e-3;    -- H
    G_V_SUPPLY : real := 12.0;      -- V  (u = +/-1.0 -> +/-12 V)
    G_DT       : time := 1 us       -- integrasyon adımı
  );
  port (
    rst    : in  std_logic;
    u_cmd  : in  q16_t;
    t_load : in  real := 0.0;       -- N*m, J*dw/dt = Kt*i - b*w - t_load
    theta  : out real;              -- rad
    omega  : out real;              -- rad/s
    i_arm  : out real;              -- A
    v_arm  : out real               -- V
  );
end entity dc_motor;

architecture sim of dc_motor is
  constant C_DT : real := real(G_DT / 1 ps) * 1.0e-12;
begin

  p_motor : process
    variable v_i     : real := 0.0;
    variable v_omega : real := 0.0;
    variable v_theta : real := 0.0;
    variable v_u     : real := 0.0;
    variable v_v     : real := 0.0;
    variable v_load  : real := 0.0;
  begin
    theta <= 0.0;
    omega <= 0.0;
    i_arm <= 0.0;
    v_arm <= 0.0;

    loop
      wait for G_DT;

      if is_x(std_logic_vector(u_cmd)) then
        v_u := 0.0;
      else
        v_u := real(to_integer(u_cmd)) / real(C_Q_ONE_RAW);
      end if;

      if v_u > 1.0 then
        v_u := 1.0;
      elsif v_u < -1.0 then
        v_u := -1.0;
      end if;
      v_v := G_V_SUPPLY * v_u;

      if t_load = real'left or t_load = real'right then
        v_load := 0.0;
      else
        v_load := t_load;
      end if;

      if rst = '1' then
        v_i     := 0.0;
        v_omega := 0.0;
        v_theta := 0.0;
      else
        -- Semi-implicit Euler: i -> omega -> theta
        v_i     := v_i + C_DT * (v_v - G_R * v_i - G_KE * v_omega) / G_L;
        v_omega := v_omega + C_DT * (G_KT * v_i - G_B * v_omega - v_load) / G_J;
        v_theta := v_theta + C_DT * v_omega;
      end if;

      i_arm <= v_i;
      omega <= v_omega;
      theta <= v_theta;
      v_arm <= v_v;
    end loop;
  end process p_motor;

end architecture sim;

-- f64 quad shared-accelerator arbiter (DECISIONS #31)
-- Four cores submit to ONE inference accelerator (weight-bandwidth
-- bound, not 4x). Round-robin grant, held until release (job done).
library ieee; use ieee.std_logic_1164.all; use ieee.numeric_std.all;
entity f64_quad_arbiter is
 port(clk,rst:in std_logic; req:in std_logic_vector(3 downto 0);
  release_in:in std_logic; grant:out std_logic_vector(3 downto 0);
  owner:out unsigned(1 downto 0); busy:out std_logic);
end entity;
architecture rtl of f64_quad_arbiter is
 signal own:unsigned(1 downto 0):=(others=>'0');
 signal held:std_logic:='0'; signal last:unsigned(1 downto 0):="11";
begin
 owner<=own; busy<=held;
 grant<=(0=>'1',others=>'0') when held='1' and own=0 else
        (1=>'1',others=>'0') when held='1' and own=1 else
        (2=>'1',others=>'0') when held='1' and own=2 else
        (3=>'1',others=>'0') when held='1' else (others=>'0');
 process(clk)
 begin
  if rising_edge(clk) then
   if rst='1' then held<='0'; last<="11";
   elsif held='1' then
    if release_in='1' then held<='0'; last<=own; end if;
   else
    for d in 1 to 4 loop
     if req(to_integer(last+d))='1' then
      own<=last+d; held<='1'; exit;
     end if;
    end loop;
   end if;
  end if;
 end process;
end architecture;

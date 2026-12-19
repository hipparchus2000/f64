library ieee; use ieee.std_logic_1164.all; use ieee.numeric_std.all;
entity tb_quad is end entity;
architecture sim of tb_quad is
 signal clk,rst,rel,busy:std_logic:='0';
 signal req,grant:std_logic_vector(3 downto 0):=(others=>'0');
 signal owner:unsigned(1 downto 0);
begin
 dut:entity work.f64_quad_arbiter port map(clk,rst,req,rel,grant,owner,busy);
 clk<=not clk after 5 ns;
 process begin
  rst<='1'; wait for 20 ns; rst<='0';
  req<="1111"; wait until rising_edge(clk); wait until rising_edge(clk);
  assert grant="0001" report "first grant core0" severity failure;
  rel<='1'; wait until rising_edge(clk); rel<='0';
  wait until rising_edge(clk); wait until rising_edge(clk);
  assert grant="0010" report "round robin core1" severity failure;
  report "TB_QUAD PASS" severity note; std.env.stop; wait;
 end process;
end architecture;

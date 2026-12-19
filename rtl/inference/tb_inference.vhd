library ieee; use ieee.std_logic_1164.all; use ieee.numeric_std.all;
entity tb_inference is end entity;
architecture sim of tb_inference is
 signal clk,rst:std_logic:='0';
 signal reg_addr:unsigned(5 downto 0):=(others=>'0');
 signal reg_wdata:unsigned(63 downto 0):=(others=>'0');
 signal reg_we:std_logic:='0'; signal reg_rdata:unsigned(63 downto 0);
 signal mem_addr,mem_wdata,mem_rdata:unsigned(31 downto 0);
 signal mem_req,mem_we,mem_ack,irq,busy_o,done_o:std_logic;
 type mem_t is array(0 to 255) of unsigned(7 downto 0);
 signal mem:mem_t:=(0=>x"01",1=>x"FE",2=>x"03",3=>x"04",4=>x"05",5=>x"FA",16=>x"07",17=>x"08",18=>x"F7",19=>x"0A",20=>x"0B",21=>x"F4",others=>(others=>'0'));
begin
 dut:entity work.f64_inference port map(clk,rst,reg_addr,reg_wdata,reg_we,reg_rdata,mem_addr,mem_req,mem_we,mem_wdata,mem_rdata,mem_ack,irq,busy_o,done_o);
 clk<=not clk after 5 ns;
 process(clk) begin if rising_edge(clk) then mem_ack<=mem_req; end if; end process;
 mem_rdata<=unsigned(std_logic_vector(mem(to_integer(mem_addr(7 downto 2)&"00")+3))&std_logic_vector(mem(to_integer(mem_addr(7 downto 2)&"00")+2))&std_logic_vector(mem(to_integer(mem_addr(7 downto 2)&"00")+1))&std_logic_vector(mem(to_integer(mem_addr(7 downto 2)&"00"))));
 process(clk) begin
  if rising_edge(clk) and mem_req='1' and mem_we='1' then
   for b in 0 to 3 loop mem(to_integer(mem_addr(7 downto 0))+b)<=mem_wdata(b*8+7 downto b*8); end loop;
  end if;
 end process;
 process
  procedure wr(a:natural; v:natural) is begin
   reg_addr<=to_unsigned(a,6); reg_wdata<=to_unsigned(v,64); reg_we<='1';
   wait until rising_edge(clk); reg_we<='0'; wait until rising_edge(clk);
  end procedure;
  impure function rd32(a:natural) return integer is begin
   return to_integer(signed(std_logic_vector(mem(a+3))&std_logic_vector(mem(a+2))&std_logic_vector(mem(a+1))&std_logic_vector(mem(a))));
  end function;
 begin
  -- A at 0: 1,-2,3,4,5,-6  B at 16: 7,8,-9,10,11,-12  C at 64
  mem(0)<=x"01";mem(1)<=x"FE";mem(2)<=x"03";mem(3)<=x"04";mem(4)<=x"05";mem(5)<=x"FA";
  mem(16)<=x"07";mem(17)<=x"08";mem(18)<=x"F7";mem(19)<=x"0A";mem(20)<=x"0B";mem(21)<=x"F4";
  rst<='1'; wait for 20 ns; rst<='0'; wait until rising_edge(clk);
  wr(2,0); wr(3,16); wr(4,64); wr(5,2); wr(6,3); wr(7,2); wr(8,16#101#);
  wr(0,3);
  wait until irq='1' for 10 us;
  assert irq='1' report "no irq/done" severity failure;
  report "C="&integer'image(rd32(64))&","&integer'image(rd32(68))&","&integer'image(rd32(72))&","&integer'image(rd32(76)) severity note;
  assert rd32(64)=29 report "C00" severity failure;
  assert rd32(68)=0 report "C01 relu" severity failure;
  assert rd32(72)=0 report "C10 relu" severity failure;
  assert rd32(76)=77 report "C11" severity failure;
  report "TB_INFERENCE PASS" severity note;
  std.env.stop; wait;
 end process;
end architecture;

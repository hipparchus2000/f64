library ieee; use ieee.std_logic_1164.all; use ieee.numeric_std.all;
entity tb_blitter is end entity;
architecture sim of tb_blitter is
 signal clk,rst:std_logic:='0';
 signal reg_addr:unsigned(5 downto 0):=(others=>'0');
 signal reg_wdata:unsigned(63 downto 0):=(others=>'0');
 signal reg_we:std_logic:='0'; signal reg_rdata:unsigned(63 downto 0);
 signal mem_addr,mem_wdata,mem_rdata:unsigned(31 downto 0);
 signal mem_req,mem_we,mem_ack,irq,busy_o,done_o:std_logic;
 type mem_t is array(0 to 255) of unsigned(31 downto 0);
 signal mem:mem_t:=(0=>x"FF804020",16=>x"FF102030",others=>(others=>'0'));
begin
 dut:entity work.f64_blitter port map(clk,rst,reg_addr,reg_wdata,reg_we,reg_rdata,mem_addr,mem_req,mem_we,mem_wdata,mem_rdata,mem_ack,irq,busy_o,done_o);
 clk<=not clk after 5 ns;
 process(clk) begin if rising_edge(clk) then mem_ack<=mem_req; end if; end process;
 mem_rdata<=mem(to_integer(mem_addr(9 downto 2)));
 process(clk) begin
  if rising_edge(clk) and mem_req='1' and mem_we='1' then
   mem(to_integer(mem_addr(9 downto 2)))<=mem_wdata;
  end if;
 end process;
 process
  procedure wr(a:natural; v:natural) is begin
   reg_addr<=to_unsigned(a,6); reg_wdata<=to_unsigned(v,64); reg_we<='1';
   wait until rising_edge(clk); reg_we<='0'; wait until rising_edge(clk);
  end procedure;
 begin
  rst<='1'; wait for 20 ns; rst<='0'; wait until rising_edge(clk);
  -- alpha blend 1x1 src word0 -> dst word16, alpha128 mode2
  wr(2,0); wr(3,64); wr(4,1); wr(5,1); wr(6,1); wr(7,1);
  wr(8,128*256+2); wr(0,3);
  wait until irq='1' for 10 us;
  assert irq='1' report "no irq" severity failure;
  report "px="&to_hstring(std_logic_vector(mem(16))) severity note;
  assert mem(16)=x"FF472F27" report "blend mismatch" severity failure;
  wr(1,1);
  -- fill 2x2 colour at dst word32 stride4
  wr(3,128); wr(5,4); wr(6,2); wr(7,2); wr(8,0);
  reg_addr<=to_unsigned(9,6); reg_wdata<=x"00000000FF112233"; reg_we<='1'; wait until rising_edge(clk); reg_we<='0'; wait until rising_edge(clk); wr(0,3);
  wait until irq='1' for 10 us;
  assert mem(32)=x"FF112233" and mem(33)=x"FF112233" and mem(36)=x"FF112233" and mem(37)=x"FF112233"
   report "fill mismatch" severity failure;
  report "TB_BLITTER PASS" severity note;
  std.env.stop; wait;
 end process;
end architecture;

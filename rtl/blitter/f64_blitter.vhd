-- f64 blitter (Stage 8b, after inference per DECISIONS #18)
-- 2D XRGB8888 fill / copy / alpha-blend. MMIO page 0x1000D000,
-- PLIC source 10 on integration. Regs (8-byte slots):
-- 0 ctrl/start+irq_en 1 status 2 src 3 dst 4 src_stride 5 dst_stride
-- 6 width 7 height 8 cfg: mode[1:0] (0 fill,1 copy,2 alpha), alpha[15:8]
-- 9 colour
library ieee; use ieee.std_logic_1164.all; use ieee.numeric_std.all;
entity f64_blitter is
 port(clk,rst:in std_logic;
  reg_addr:in unsigned(5 downto 0); reg_wdata:in unsigned(63 downto 0);
  reg_we:in std_logic; reg_rdata:out unsigned(63 downto 0);
  mem_addr:out unsigned(31 downto 0):=(others=>'0'); mem_req:out std_logic;
  mem_we:out std_logic; mem_wdata:out unsigned(31 downto 0):=(others=>'0');
  mem_rdata:in unsigned(31 downto 0); mem_ack:in std_logic;
  irq:out std_logic;
  busy_o:out std_logic; done_o:out std_logic);
end entity;
architecture rtl of f64_blitter is
 type state_t is (IDLE,FETCH_SRC,FETCH_DST,WRITE_PX,DONE_S);
 signal st:state_t:=IDLE;
 signal src,dst:unsigned(31 downto 0):=(others=>'0');
 signal sstride,dstride,width,height:unsigned(15 downto 0):=(others=>'0');
 signal mode:unsigned(1 downto 0):=(others=>'0');
 signal alpha:unsigned(7 downto 0):=(others=>'0');
 signal colour:unsigned(31 downto 0):=(others=>'0');
 signal done_r,irq_en,busy_r:std_logic:='0';
 signal ph:std_logic:='0';
 signal x,y:unsigned(15 downto 0):=(others=>'0');
 signal src_px:unsigned(31 downto 0):=(others=>'0');
 function blend(s,d:unsigned(31 downto 0); a:unsigned(7 downto 0)) return unsigned is
  variable r:unsigned(31 downto 0); variable t:unsigned(16 downto 0);
 begin
  for c in 0 to 2 loop
   t:=resize(s(c*8+7 downto c*8)*a,17)+resize(d(c*8+7 downto c*8)*(255-a),17);
   r(c*8+7 downto c*8):=t(15 downto 8);
  end loop;
  r(31 downto 24):=x"FF"; return r;
 end function;
begin
 busy_r<='0' when st=IDLE else '1';
 irq<=done_r and irq_en;
 busy_o<=busy_r; done_o<=done_r;
 process(reg_addr,st,done_r,irq_en,src,dst,sstride,dstride,width,height,mode,alpha,colour)
 begin
  case to_integer(reg_addr) is
   when 0=>reg_rdata<=(0=>irq_en,others=>'0');
   when 1=>reg_rdata<=(0=>done_r,1=>busy_r,others=>'0');
   when 2=>reg_rdata<=resize(src,64); when 3=>reg_rdata<=resize(dst,64);
   when 4=>reg_rdata<=resize(sstride,64); when 5=>reg_rdata<=resize(dstride,64);
   when 6=>reg_rdata<=resize(width,64); when 7=>reg_rdata<=resize(height,64);
   when 8=>reg_rdata<=(15 downto 8=>alpha,1 downto 0=>mode,others=>'0');
   when 9=>reg_rdata<=resize(colour,64);
   when others=>reg_rdata<=(others=>'0');
  end case;
 end process;
 process(clk)
 begin
  if rising_edge(clk) then
   mem_req<='0'; mem_we<='0';
   if rst='1' then st<=IDLE; done_r<='0'; irq_en<='0';
   else
    if reg_we='1' and st=IDLE then
     case to_integer(reg_addr) is
      when 0=>irq_en<=reg_wdata(0);
        if reg_wdata(1)='1' and width/=0 and height/=0 then
         x<=(others=>'0'); y<=(others=>'0'); done_r<='0';
         if mode=0 then st<=WRITE_PX; else st<=FETCH_SRC; end if; end if;
      when 1=>if reg_wdata(0)='1' then done_r<='0'; end if;
      when 2=>src<=reg_wdata(31 downto 0); when 3=>dst<=reg_wdata(31 downto 0);
      when 4=>sstride<=reg_wdata(15 downto 0); when 5=>dstride<=reg_wdata(15 downto 0);
      when 6=>width<=reg_wdata(15 downto 0); when 7=>height<=reg_wdata(15 downto 0);
      when 8=>mode<=reg_wdata(1 downto 0); alpha<=reg_wdata(15 downto 8);
      when 9=>colour<=reg_wdata(31 downto 0);
      when others=>null;
     end case;
    end if;
    case st is
     when IDLE=>null;
     when FETCH_SRC=>
      mem_addr<=src+resize((y*sstride+x)*4,32); mem_req<='1';
      if ph='0' then ph<='1';
      elsif mem_ack='1' then ph<='0'; src_px<=mem_rdata;
       if mode=2 then st<=FETCH_DST; else st<=WRITE_PX; end if; end if;
     when FETCH_DST=>
      mem_addr<=dst+resize((y*dstride+x)*4,32); mem_req<='1';
      if ph='0' then ph<='1';
      elsif mem_ack='1' then ph<='0'; src_px<=blend(src_px,mem_rdata,alpha); st<=WRITE_PX; end if;
     when WRITE_PX=>
      mem_addr<=dst+resize((y*dstride+x)*4,32); mem_req<='1'; mem_we<='1';
      if mode=0 then mem_wdata<=colour; else mem_wdata<=src_px; end if;
      if ph='0' then ph<='1';
      elsif mem_ack='1' then ph<='0';
       if x+1<width then x<=x+1; if mode=0 then st<=WRITE_PX; else st<=FETCH_SRC; end if;
       elsif y+1<height then x<=(others=>'0'); y<=y+1;
        if mode=0 then st<=WRITE_PX; else st<=FETCH_SRC; end if;
       else st<=DONE_S; end if;
      end if;
     when DONE_S=>done_r<='1'; st<=IDLE;
    end case;
   end if;
  end if;
 end process;
end architecture;

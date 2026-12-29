-- f64 inference accelerator (Stage 8a, DECISIONS #18/#31/#34)
-- Int8 matmul C[MxN] = requantise(A[MxK] * B[KxN]) with optional ReLU.
-- MMIO page 0x1000C000 (integration in f64_soc is a follow-on slice;
-- this entity exposes the register bus + a simple DMA word port so it
-- can be verified standalone and shared unchanged by rtl/quad/).
-- Regs (8-byte slots): 0 ctrl/start(W) 1 status/done+irq(R,W1C)
--  2 A addr 3 B addr 4 C addr 5 M 6 K 7 N 8 cfg: shift[7:0], relu[8]
library ieee; use ieee.std_logic_1164.all; use ieee.numeric_std.all;
entity f64_inference is
 port(clk,rst:in std_logic;
  reg_addr:in unsigned(5 downto 0); reg_wdata:in unsigned(63 downto 0);
  reg_we:in std_logic; reg_rdata:out unsigned(63 downto 0);
  mem_addr:out unsigned(31 downto 0):=(others=>'0'); mem_req:out std_logic;
  mem_we:out std_logic; mem_wdata:out unsigned(31 downto 0):=(others=>'0');
  mem_rdata:in unsigned(31 downto 0); mem_ack:in std_logic;
  irq:out std_logic;
  busy_o:out std_logic; done_o:out std_logic);
end entity;
architecture rtl of f64_inference is
 type state_t is (IDLE,FETCH_A,FETCH_B,WRITE_C,DONE_S);
 signal st:state_t:=IDLE;
 signal a_addr,b_addr,c_addr:unsigned(31 downto 0):=(others=>'0');
 signal m_dim,k_dim,n_dim:unsigned(15 downto 0):=(others=>'0');
 signal shift_amt:unsigned(7 downto 0):=(others=>'0');
 signal relu_en,done_r,irq_en,busy_r:std_logic:='0';
 signal ph:std_logic:='0';
 signal i,j,k:unsigned(15 downto 0):=(others=>'0');
 signal acc:signed(31 downto 0):=(others=>'0');
 signal a_val:signed(7 downto 0):=(others=>'0');
 function byte_of(w:unsigned(31 downto 0); a:unsigned(31 downto 0)) return signed is
 begin
  case a(1 downto 0) is
   when "00"=>return signed(w(7 downto 0));
   when "01"=>return signed(w(15 downto 8));
   when "10"=>return signed(w(23 downto 16));
   when others=>return signed(w(31 downto 24));
  end case;
 end function;
begin
 busy_r<='0' when st=IDLE else '1';
 irq<=done_r and irq_en;
 busy_o<=busy_r; done_o<=done_r;
 process(reg_addr,st,done_r,irq_en,busy_r,a_addr,b_addr,c_addr,m_dim,k_dim,n_dim,shift_amt,relu_en)
 begin
  case to_integer(reg_addr) is
   when 0=>reg_rdata<=(0=>irq_en,others=>'0');
   when 1=>reg_rdata<=(0=>done_r,1=>busy_r,others=>'0');
   when 2=>reg_rdata<=resize(a_addr,64);
   when 3=>reg_rdata<=resize(b_addr,64);
   when 4=>reg_rdata<=resize(c_addr,64);
   when 5=>reg_rdata<=resize(m_dim,64);
   when 6=>reg_rdata<=resize(k_dim,64);
   when 7=>reg_rdata<=resize(n_dim,64);
   when 8=>reg_rdata<=(8=>relu_en,7 downto 0=>shift_amt,others=>'0');
   when others=>reg_rdata<=(others=>'0');
  end case;
 end process;
 process(clk)
  variable res:signed(31 downto 0);
 begin
  if rising_edge(clk) then
   mem_req<='0'; mem_we<='0';
   if rst='1' then st<=IDLE; done_r<='0'; irq_en<='0';
   else
    if reg_we='1' and st=IDLE then
     case to_integer(reg_addr) is
      when 0=>irq_en<=reg_wdata(0);
        if reg_wdata(1)='1' and m_dim/=0 and k_dim/=0 and n_dim/=0 then
         i<=(others=>'0'); j<=(others=>'0'); k<=(others=>'0');
         acc<=(others=>'0'); done_r<='0'; st<=FETCH_A; end if;
      when 1=>if reg_wdata(0)='1' then done_r<='0'; end if;
      when 2=>a_addr<=reg_wdata(31 downto 0);
      when 3=>b_addr<=reg_wdata(31 downto 0);
      when 4=>c_addr<=reg_wdata(31 downto 0);
      when 5=>m_dim<=reg_wdata(15 downto 0);
      when 6=>k_dim<=reg_wdata(15 downto 0);
      when 7=>n_dim<=reg_wdata(15 downto 0);
      when 8=>shift_amt<=reg_wdata(7 downto 0); relu_en<=reg_wdata(8);
      when others=>null;
     end case;
    end if;
    case st is
     when IDLE=>null;
     when FETCH_A=>
      mem_addr<=a_addr+resize(i*k_dim+k,32); mem_req<='1';
      if ph='0' then ph<='1';
      elsif mem_ack='1' then ph<='0'; a_val<=byte_of(mem_rdata,a_addr+resize(i*k_dim+k,32)); st<=FETCH_B; end if;
     when FETCH_B=>
      mem_addr<=b_addr+resize(k*n_dim+j,32); mem_req<='1';
      if ph='0' then ph<='1';
      elsif mem_ack='1' then ph<='0';
       acc<=acc+resize(a_val*byte_of(mem_rdata,b_addr+resize(k*n_dim+j,32)),32);
       if k+1=k_dim then st<=WRITE_C; else k<=k+1; st<=FETCH_A; end if;
      end if;
     when WRITE_C=>
      res:=shift_right(acc,to_integer(shift_amt));
      if relu_en='1' and res<0 then res:=(others=>'0'); end if;
      mem_addr<=c_addr+resize((i*n_dim+j)*4,32); mem_wdata<=unsigned(res);
      mem_req<='1'; mem_we<='1';
      if ph='0' then ph<='1';
      elsif mem_ack='1' then ph<='0';
       acc<=(others=>'0'); k<=(others=>'0');
       if j+1<n_dim then j<=j+1; st<=FETCH_A;
       elsif i+1<m_dim then i<=i+1; j<=(others=>'0'); st<=FETCH_A;
       else st<=DONE_S; end if;
      end if;
     when DONE_S=>done_r<='1'; st<=IDLE;
    end case;
   end if;
  end if;
 end process;
end architecture;

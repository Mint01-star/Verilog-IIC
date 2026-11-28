//=============================MODULE DESCRIPTION===============================
//FILE      :   i2c_ctrl.V
//EDITION   :   2026/09/29
//OPERATE   :   Create
//OPERATOR  :   ChenJian
//FUNCTION  :   I2C protocol implementation
//=================================TIME SCALE===================================

`timescale 1ns/100ps

//=================================IN/OUT PORT==================================

module i2c_ctrl
    (
    //GLB
    input   wire                    clk_100M                    ,   //input module clk
    input   wire                    rst_100M                    ,   //input module async reset
    //Ctrl
    input   wire                    i2c_enable                  ,   //input i2c module enable
    //TX_FIFO
    input   wire                    i2c_tx_wren                 ,   //input i2c tx fifo write enable
    input   wire                    i2c_tx_raise                ,   //input i2c tx fifo write push
    input   wire    [15:0]          i2c_tx_wdata                ,   //input i2c tx fifo write data
    output  wire    [15:0]          i2c_tx_unusedskew           ,   //output i2c tx fifo unused space
    //RX_FIFO
    input   wire                    i2c_rx_down                 ,   //input i2c rx fifo read pop
    input   wire                    i2c_rx_clear                ,   //input i2c rx fifo clear
    input   wire                    i2c_rx_rden                 ,   //input i2c rx fifo read enable
    output  wire    [15:0]          i2c_rx_rdata                ,   //output i2c rx fifo read data
    output  reg     [ 7:0]          i2c_rx_frame                ,   //output i2c rx fifo frame count
    //I2c_Port
    output  reg                     i2c_clk                     ,   //output i2c scl clock
    input   wire                    i2c_clk_in                  ,   //output i2c scl clock
    output  reg                     i2c_sdo                     ,   //output i2c sda out
    input   wire                    i2c_sdi                     ,   //input i2c sda in
    output  reg                     i2c_dir                     ,   //output i2c sda direction (1-out, 0-in)
    //I2c_Monitor
    output  reg     [ 7:0]          i2c_wr_right_cnt            ,   //output i2c write success count
    output  reg     [ 7:0]          i2c_wr_error_cnt            ,   //output i2c write error count
    output  reg     [ 7:0]          i2c_rd_right_cnt            ,   //output i2c read success count
    output  reg     [ 7:0]          i2c_rd_error_cnt            ,   //output i2c read error count
    output  reg     [ 7:0]          i2c_rd_drop_cnt                 //output i2c read drop count
    );

//===============================PARAMETER DEFINE===============================

parameter       RUN_MODE        = 1'b0                          ;   //0-normal,1-sim
parameter       FREQ_SEL        = 2'd0                          ;   //0-2.5MHz,1-5MHz,2-10MHz (based on 100MHz clk)

//===============================VARIABLE DEFINE================================

//TX_FIFO
wire    [15:0]                  i2c_tx_usedskew                 ;
reg                             i2c_tx_rden                     ;
wire    [15:0]                  i2c_tx_rdata                    ;
reg     [ 7:0]                  i2c_tx_frame                    ;
reg                             i2c_tx_down                     ;
reg                             i2c_tx_clear                    ;
//Info
reg     [15:0]                  i2c_oper_length                 ;
reg     [ 6:0]                  i2c_oper_cs_addr                ;
reg     [ 7:0]                  i2c_oper_smpcnt                 ;
reg                             i2c_oper_type                   ;   //0-write,1-read
reg     [15:0]                  i2c_oper_reg_addr               ;
reg     [ 1:0]                  i2c_oper_step                   ;   //0-w_addr,1-w_data,2-w_sr_addr,3-r_data
//Ctrl
reg                             competition_flag                ;
reg     [15:0]                  i2c_sdi_filter                  ;
reg                             i2c_sdi_d                       ;
//c_state
reg     [ 6:0]                  c_state                         ;
reg     [ 6:0]                  n_state                         ;
reg     [ 7:0]                  wait_cnt                        ;
reg     [ 8:0]                  freq_cnt                        ;
reg     [ 8:0]                  freq_cnt_max                    ;
reg     [ 2:0]                  bits_cnt                        ;
parameter       ST_IDLE        = 7'b0000001                     ;
parameter       ST_INFO        = 7'b0000010                     ;
parameter       ST_START       = 7'b0000100                     ;
parameter       ST_WRITE       = 7'b0001000                     ;
parameter       ST_READ        = 7'b0010000                     ;
parameter       ST_ACK         = 7'b0100000                     ;
parameter       ST_END         = 7'b1000000                     ;
//W/R
reg     [15:0]                  i2c_oper_byte_cnt               ;
reg     [23:0]                  i2c_tx_shift                    ;
reg     [15:0]                  i2c_rx_shift                    ;
reg                             i2c_set_pls                     ;
reg                             i2c_sam_pls                     ;
reg                             ack_valid                       ;
//RX_FIFO
reg                             i2c_rx_clear_d                  ;
reg                             i2c_rx_wren                     ;
reg     [15:0]                  i2c_rx_wdata                    ;
reg                             i2c_rx_raise                    ;
wire    [15:0]                  i2c_rx_usedskew                 ;
wire    [15:0]                  i2c_rx_unusedskew               ;

//==================================MAIN DEFINE=================================

//----------------------------------IP CORE-------------------------------------
//IP TYPE       :   sync FIFO
//IP FUNCTION   :   data save
//IP PARAMETER  :   A is 16*32768, B is 16*32768, sync clock, A and B output register
//IP INFORMATION:
//ADDR0:0X55AA
//ADDR1:length(16)
//ADDR2:smpcnt(8),i2c_oper_type(1),operate_cs_addr(7)
//ADDR3:operate_reg_addr(16)
//ADDR4:data(16)
//------------------------------------------------------------------------------
//i2c_tx_frame
always @(posedge clk_100M or posedge rst_100M)
    if(rst_100M)
        i2c_tx_frame <= 8'h00;
    else if(i2c_tx_clear)
        i2c_tx_frame <= 8'h00;
    else if(i2c_tx_raise &&(!i2c_tx_down)&&(i2c_tx_frame!=8'd255))
        i2c_tx_frame <= i2c_tx_frame + 8'd1;
    else if(i2c_tx_down &&(!i2c_tx_raise)&&(i2c_tx_frame!=8'd0))
        i2c_tx_frame <= i2c_tx_frame - 8'd1;
    else
        i2c_tx_frame <= i2c_tx_frame;

//i2c_tx_clear
always @(posedge clk_100M or posedge rst_100M)
    if(rst_100M)
        i2c_tx_clear <= 1'b1;
    else if(!i2c_enable)
        i2c_tx_clear <= 1'b1;
    else if((c_state==ST_INFO)&&(n_state==ST_IDLE))
        i2c_tx_clear <= 1'b1;
    else if((c_state==ST_ACK)&&(n_state==ST_IDLE))
        i2c_tx_clear <= 1'b1;
    else
        i2c_tx_clear <= 1'b0;

//i2c_tx_fifo
i2c_fifo i2c_tx_fifo
    (
    .clk                        ( clk_100M                  ),
    .rst                        ( i2c_tx_clear              ),
    .wr_en                      ( i2c_tx_wren               ),
    .wr_data                    ( i2c_tx_wdata              ),
    .wr_full                    (                           ),
    .wr_water_level             ( i2c_tx_usedskew           ),
    .rd_en                      ( i2c_tx_rden               ),
    .rd_data                    ( i2c_tx_rdata              ),
    .rd_empty                   (                           )
    );

//i2c_tx_unusedskew
assign i2c_tx_unusedskew = 16'h8000 - i2c_tx_usedskew;

//i2c_tx_down
always @(posedge clk_100M or posedge rst_100M)
    if(rst_100M)
        i2c_tx_down <= 1'b0;
    else if((c_state==ST_ACK)&&(n_state==ST_END))
        i2c_tx_down <= 1'b1;
    else
        i2c_tx_down <= 1'b0;

//i2c_tx_rden
always @(posedge clk_100M or posedge rst_100M)
    if(rst_100M)
        i2c_tx_rden <= 1'b0;
    else if((c_state==ST_INFO)&&(wait_cnt<=8'd3))
        i2c_tx_rden <= 1'b1;
    else if((c_state==ST_ACK)&&(i2c_oper_type==1'b0)&&(i2c_oper_byte_cnt[0]==1'b0)&&(i2c_oper_byte_cnt<i2c_oper_length)&& i2c_set_pls)
        i2c_tx_rden <= 1'b1;
    else
        i2c_tx_rden <= 1'b0;

//Info
//i2c_oper_length
always @(posedge clk_100M or posedge rst_100M)
    if(rst_100M)
        i2c_oper_length <= 16'h0000;
    else if((c_state==ST_INFO)&&(wait_cnt==8'd3))
        i2c_oper_length <= i2c_tx_rdata[15:0] - 16'd4;
    else if((c_state==ST_ACK)&&(n_state==ST_START)&&(i2c_oper_step[0]==1'b1))
        i2c_oper_length <= i2c_oper_length - i2c_oper_byte_cnt;
    else
        i2c_oper_length <= i2c_oper_length;

//i2c_oper_cs_addr
always @(posedge clk_100M or posedge rst_100M)
    if(rst_100M)
        i2c_oper_cs_addr <= 7'h00;
    else if((c_state==ST_INFO)&&(wait_cnt==8'd4))
        i2c_oper_cs_addr <= i2c_tx_rdata[6:0];
    else
        i2c_oper_cs_addr <= i2c_oper_cs_addr;

//i2c_oper_type
always @(posedge clk_100M or posedge rst_100M)
    if(rst_100M)
        i2c_oper_type <= 1'b0;
    else if((c_state==ST_INFO)&&(wait_cnt==8'd4))
        i2c_oper_type <= i2c_tx_rdata[7];
    else
        i2c_oper_type <= i2c_oper_type;

//i2c_oper_smpcnt
always @(posedge clk_100M or posedge rst_100M)
    if(rst_100M)
        i2c_oper_smpcnt <= 8'd0;
    else if((c_state==ST_INFO)&&(wait_cnt==8'd4))
        i2c_oper_smpcnt <= i2c_tx_rdata[15:8];
    else
        i2c_oper_smpcnt <= i2c_oper_smpcnt;

//i2c_oper_reg_addr
always @(posedge clk_100M or posedge rst_100M)
    if(rst_100M)
        i2c_oper_reg_addr <= 16'd0;
    else if((c_state==ST_INFO)&&(wait_cnt==8'd5))
        i2c_oper_reg_addr <= i2c_tx_rdata;
    else if((c_state!=ST_ACK)&&(n_state==ST_ACK)&&(i2c_oper_step[0]==1'b1))
        i2c_oper_reg_addr <= i2c_oper_reg_addr + 16'd1;
    else
        i2c_oper_reg_addr <= i2c_oper_reg_addr;

//-----------------------------------GLOBAL-------------------------------------

//freq_cnt_max
always @(posedge clk_100M or posedge rst_100M)
    if(rst_100M)
        freq_cnt_max <= 9'd0;
    else
        case(FREQ_SEL)
            2'd0: freq_cnt_max <= 9'd499;   //100kHz
            2'd1: freq_cnt_max <= 9'd124;   //400kHz
            2'd2: freq_cnt_max <= 9'd49;    //1MHz
            default: freq_cnt_max <= 9'd499;//100kHz
        endcase

//freq_cnt
always @(posedge clk_100M or posedge rst_100M)
    if(rst_100M)
        freq_cnt <= 9'd0;
    else if((c_state == ST_IDLE)||(c_state == ST_INFO))
        freq_cnt <= 9'd0;
    else if(freq_cnt==freq_cnt_max)
        freq_cnt <= 9'd0;
    else
        freq_cnt <= freq_cnt + 9'd1;

//bits_cnt
always @(posedge clk_100M or posedge rst_100M)
    if(rst_100M)
        bits_cnt <= 3'd0;
    else if(c_state != n_state)
        bits_cnt <= 3'd0;
    else if((freq_cnt == freq_cnt_max)&& i2c_clk)
        bits_cnt <= bits_cnt + 3'd1;
    else
        bits_cnt <= bits_cnt;

//wait_cnt
always @(posedge clk_100M or posedge rst_100M)
    if(rst_100M)
        wait_cnt <= 8'd0;
    else if(c_state != n_state)
        wait_cnt <= 8'd0;
    else
        wait_cnt <= wait_cnt + 8'd1;

//-------------------------------state first--------------------------------

//c_state
always @(posedge clk_100M or posedge rst_100M)
    if(rst_100M)
        c_state <= ST_IDLE;
    else
        c_state <= n_state;

//-------------------------------state second-------------------------------

//n_state
always @(*)
    if(rst_100M)
        n_state = ST_IDLE;
    else
        case(c_state)
            ST_IDLE:
                if(i2c_enable &&(i2c_tx_frame!=8'd0)&& i2c_sdi_filter && i2c_clk_in)
                    n_state = ST_INFO;
                else
                    n_state = c_state;
            ST_INFO:
                if((wait_cnt == 8'd2)&&(i2c_tx_rdata!==16'h55aa))
                    n_state = ST_IDLE;
                else if(wait_cnt == 8'hff)
                    n_state = ST_START;
                else
                    n_state = c_state;
            ST_START:
                if((freq_cnt == freq_cnt_max)&& i2c_clk)
                    n_state = ST_WRITE;
                else
                    n_state = c_state;
            ST_WRITE:
                if((i2c_oper_step[0]==1'b0)&&(i2c_sdi!=i2c_sdo)&& i2c_sam_pls)
                    n_state = ST_END;
                else if((freq_cnt == freq_cnt_max)&&(bits_cnt == 3'd7)&& i2c_clk)
                    n_state = ST_ACK;
                else
                    n_state = c_state;
            ST_READ:
                if((freq_cnt == freq_cnt_max)&&(bits_cnt == 3'd7)&& i2c_clk)
                    n_state = ST_ACK;
                else
                    n_state = c_state;
            ST_ACK:
                if((!ack_valid)&&(freq_cnt == freq_cnt_max)&& i2c_clk)
                    n_state = ST_END;
                else if((i2c_oper_step[0]==1'b1)&&(i2c_oper_byte_cnt==i2c_oper_length)&&(freq_cnt == freq_cnt_max)&& i2c_clk)
                    n_state = ST_END;
                else if((i2c_oper_step[0]==1'b1)&&(i2c_oper_reg_addr[11:0]==12'd0)&&(i2c_oper_byte_cnt!=16'd0)&&(freq_cnt == freq_cnt_max)&& i2c_clk)
                    n_state = ST_START;
                else if((i2c_oper_step<=2'd1)&&(freq_cnt == freq_cnt_max)&& i2c_clk)
                    n_state = ST_WRITE;
                else if((i2c_oper_step==2'd2)&&(freq_cnt == freq_cnt_max)&& i2c_clk)
                    n_state = ST_START;
                else if((i2c_oper_step==2'd3)&&(freq_cnt == freq_cnt_max)&& i2c_clk)
                    n_state = ST_READ;
                else
                    n_state = c_state;
            ST_END:
                if(competition_flag &&(freq_cnt == freq_cnt_max)&& i2c_clk)
                    n_state = ST_IDLE;
                else if((!i2c_sdi_d)&&(i2c_sdi_filter==16'hffff)&& i2c_clk_in)
                    n_state = ST_IDLE;
                else
                    n_state = c_state;
            default:
                n_state = ST_IDLE;
        endcase

//------------------------------------SAMPLE------------------------------------

//i2c_sdi_filter
always @(posedge clk_100M or posedge rst_100M)
    if(rst_100M)
        i2c_sdi_filter <= 16'd0;
    else
        i2c_sdi_filter <= {i2c_sdi_filter[14:0], i2c_sdi};

//i2c_sdi_d
always @(posedge clk_100M or posedge rst_100M)
    if(rst_100M)
        i2c_sdi_d <= 1'b0;
    else if(i2c_sdi_filter==16'hffff)
        i2c_sdi_d <= 1'b1;
    else if(i2c_sdi_filter==16'h0000)
        i2c_sdi_d <= 1'b0;
    else
        i2c_sdi_d <= i2c_sdi_d;

//competition_flag
always @(posedge clk_100M or posedge rst_100M)
    if(rst_100M)
        competition_flag <= 1'b1;
    else if(c_state == ST_IDLE)
        competition_flag <= 1'b1;
    else if((c_state==ST_WRITE)&&(n_state==ST_END))
        competition_flag <= 1'b0;
    else
        competition_flag <= competition_flag;

//i2c_oper_step
always @(posedge clk_100M or posedge rst_100M)
    if(rst_100M)
        i2c_oper_step <= 2'd0;
    else if(c_state == ST_IDLE)
        i2c_oper_step <= 2'd0;
    else if((c_state==ST_ACK)&&(n_state==ST_START)&&(i2c_oper_step[0]==1'b1))
        i2c_oper_step <= 2'd0;
    else if((c_state != ST_ACK)&&(n_state == ST_ACK)&&(i2c_oper_byte_cnt==16'd2)&&(i2c_oper_type==1'b0)&&(i2c_oper_step==2'd0))
        i2c_oper_step <= 2'd1;
    else if((c_state != ST_ACK)&&(n_state == ST_ACK)&&(i2c_oper_byte_cnt==16'd2)&&(i2c_oper_type==1'b1)&&(i2c_oper_step==2'd0))
        i2c_oper_step <= 2'd2;
    else if((c_state != ST_ACK)&&(n_state == ST_ACK)&&(i2c_oper_byte_cnt==16'd0)&&(i2c_oper_type==1'b1)&&(i2c_oper_step==2'd2))
        i2c_oper_step <= 2'd3;
    else
        i2c_oper_step <= i2c_oper_step;

//i2c_oper_byte_cnt
always @(posedge clk_100M or posedge rst_100M)
    if(rst_100M)
        i2c_oper_byte_cnt <= 16'h00;
    else if(c_state == ST_IDLE)
        i2c_oper_byte_cnt <= 16'h00;
    else if((c_state != ST_ACK)&&(n_state == ST_ACK)&&(i2c_oper_byte_cnt==16'd2)&&(i2c_oper_step==2'd0))
        i2c_oper_byte_cnt <= 16'h00;
    else if((c_state != ST_ACK)&&(n_state == ST_ACK)&&(i2c_oper_byte_cnt==16'd0)&&(i2c_oper_step==2'd2))
        i2c_oper_byte_cnt <= 16'h00;
    else if((c_state != ST_ACK)&&(n_state == ST_ACK))
        i2c_oper_byte_cnt <= i2c_oper_byte_cnt + 16'h01;
    else
        i2c_oper_byte_cnt <= i2c_oper_byte_cnt;

//i2c_set_pls
always @(posedge clk_100M or posedge rst_100M)
    if(rst_100M)
        i2c_set_pls <= 1'b0;
    else if((freq_cnt=={1'b0,freq_cnt_max[8:1]})&&(!i2c_clk))
        i2c_set_pls <= 1'b1;
    else
        i2c_set_pls <= 1'b0;

//i2c_sam_pls
always @(posedge clk_100M or posedge rst_100M)
    if(rst_100M)
        i2c_sam_pls <= 1'b0;
    else if((freq_cnt=={1'b0,freq_cnt_max[8:1]})&& i2c_clk)
        i2c_sam_pls <= 1'b1;
    else
        i2c_sam_pls <= 1'b0;

//ack_valid
always @(posedge clk_100M or posedge rst_100M)
    if(rst_100M)
        ack_valid <= 1'b0;
    else if((c_state == ST_ACK)&& i2c_sam_pls)
        ack_valid <= !i2c_sdi;
    else
        ack_valid <= ack_valid;

//i2c_tx_shift
always@(posedge clk_100M or posedge rst_100M)
    if(rst_100M)
        i2c_tx_shift <= 24'd0;
    else if((i2c_oper_step==2'b00)&&(c_state==ST_START))
        i2c_tx_shift <= {i2c_oper_cs_addr,1'b0,i2c_oper_reg_addr};
    else if((i2c_oper_step==2'b10)&&(c_state==ST_START))
        i2c_tx_shift <= {i2c_oper_cs_addr,1'b1,i2c_oper_reg_addr};
    else if((c_state==ST_ACK)&&(n_state==ST_WRITE)&&(i2c_oper_step==2'b01)&&(i2c_oper_byte_cnt[0]==1'b0))
        i2c_tx_shift <= {i2c_tx_rdata,8'd0};
    else if((c_state==ST_WRITE)&& i2c_set_pls)
        i2c_tx_shift <= i2c_tx_shift << 1;
    else
        i2c_tx_shift <= i2c_tx_shift;

//i2c_rx_shift
always@(posedge clk_100M or posedge rst_100M)
    if(rst_100M)
        i2c_rx_shift <= 16'd0;
    else if((c_state==ST_READ)&& i2c_sam_pls)
        i2c_rx_shift <= {i2c_rx_shift[14:0],i2c_sdi};
    else
        i2c_rx_shift <= i2c_rx_shift;

//----------------------------------IP CORE-------------------------------------
//IP TYPE       :   sync FIFO
//IP FUNCTION   :   data save
//IP PARAMETER  :   A is 16*32768, B is 16*32768, sync clock, A and B output register
//IP INFORMATION:
//ADDR0:0X55AA
//ADDR1:length(16)
//ADDR2:smpcnt(8),i2c_oper_type(1),operate_cs_addr(7)
//ADDR3:operate_reg_addr(16)
//ADDR4:data(16)
//------------------------------------------------------------------------------
//i2c_rx_wren
always @(posedge clk_100M or posedge rst_100M)
    if(rst_100M)
        i2c_rx_wren <= 1'b0;
    else if(!i2c_enable)
        i2c_rx_wren <= 1'b0;
    else if((c_state==ST_INFO)&&(wait_cnt==8'd4)&& i2c_tx_rdata[7] &&(i2c_rx_unusedskew>16'd3))
        i2c_rx_wren <= 1'b1;
    else if((c_state==ST_INFO)&&(wait_cnt>8'd4)&&(wait_cnt<=8'd7)&& i2c_oper_type &&(i2c_rx_unusedskew>16'd3))
        i2c_rx_wren <= 1'b1;
    else if((c_state==ST_READ)&&(n_state==ST_ACK))
        if(i2c_oper_byte_cnt[0]==1'b1)
            i2c_rx_wren <= 1'b1;
        else if((i2c_oper_byte_cnt[0]==1'b0)&&(i2c_oper_byte_cnt==i2c_oper_length-16'd1))
            i2c_rx_wren <= 1'b1;
        else
            i2c_rx_wren <= 1'b0;
    else
        i2c_rx_wren <= 1'b0;

//i2c_rx_wdata
always @(posedge clk_100M or posedge rst_100M)
    if(rst_100M)
        i2c_rx_wdata <= 16'h0000;
    else if(c_state==ST_INFO)
        case(wait_cnt)
            8'd4    :   i2c_rx_wdata <= 16'h55aa;
            8'd5    :   i2c_rx_wdata <= i2c_oper_length + 16'd4;
            8'd6    :   i2c_rx_wdata <= {i2c_oper_smpcnt,i2c_oper_type,i2c_oper_cs_addr};
            8'd7    :   i2c_rx_wdata <= i2c_oper_reg_addr;
            default :   i2c_rx_wdata <= i2c_rx_wdata;
        endcase
    else if((c_state==ST_READ)&&(n_state==ST_ACK))
        if(i2c_oper_byte_cnt[0]==1'b1)
            i2c_rx_wdata <= i2c_rx_shift;
        else if((i2c_oper_byte_cnt[0]==1'b0)&&(i2c_oper_byte_cnt==i2c_oper_length-16'd1))
            i2c_rx_wdata <= {i2c_rx_shift[7:0],8'd0};
        else
            i2c_rx_wdata <= i2c_rx_wdata;
    else
        i2c_rx_wdata <= i2c_rx_wdata;

//i2c_rx_raise
always @(posedge clk_100M or posedge rst_100M)
    if(rst_100M)
        i2c_rx_raise <= 1'b0;
    else if((c_state==ST_END)&&(n_state==ST_IDLE)&& i2c_oper_type)
        i2c_rx_raise <= 1'b1;
    else
        i2c_rx_raise <= 1'b0;

//i2c_rx_clear_d
always @(posedge clk_100M or posedge rst_100M)
    if(rst_100M)
        i2c_rx_clear_d <= 1'b1;
    else if(!i2c_enable)
        i2c_rx_clear_d <= 1'b1;
    else
        i2c_rx_clear_d <= i2c_rx_clear;

//i2c_rx_fifo
i2c_fifo i2c_rx_fifo
    (
    .clk                        ( clk_100M                  ),
    .rst                        ( i2c_rx_clear_d            ),
    .wr_en                      ( i2c_rx_wren               ),
    .wr_data                    ( i2c_rx_wdata              ),
    .wr_full                    (                           ),
    .wr_water_level             ( i2c_rx_usedskew           ),
    .rd_en                      ( i2c_rx_rden               ),
    .rd_data                    ( i2c_rx_rdata              ),
    .rd_empty                   (                           )
    );

//i2c_rx_unuseskew
assign i2c_rx_unusedskew = 16'h8000 - i2c_rx_usedskew;

//i2c_rx_frame
always @(posedge clk_100M or posedge rst_100M)
    if(rst_100M)
        i2c_rx_frame <= 8'h00;
    else if(i2c_rx_clear_d)
        i2c_rx_frame <= 8'h00;
    else if(i2c_rx_raise &&(!i2c_rx_down)&&(i2c_rx_frame!=8'd255))
        i2c_rx_frame <= i2c_rx_frame + 8'd1;
    else if(i2c_rx_down &&(!i2c_rx_raise)&&(i2c_rx_frame!=8'd0))
        i2c_rx_frame <= i2c_rx_frame - 8'd1;
    else
        i2c_rx_frame <= i2c_rx_frame;

//Port
//i2c_clk
always @(posedge clk_100M or posedge rst_100M)
    if(rst_100M)
        i2c_clk <= 1'b1;
    else if((c_state == ST_IDLE)||(c_state == ST_INFO)||(competition_flag==1'b0))
        i2c_clk <= 1'b1;
    else if((c_state == ST_END)&&(n_state == ST_IDLE))
        i2c_clk <= 1'b1;
    else if(freq_cnt==freq_cnt_max)
        i2c_clk <= ~i2c_clk;
    else
        i2c_clk <= i2c_clk;

//i2c_sdo
always @(posedge clk_100M or posedge rst_100M)
    if(rst_100M)
        i2c_sdo <= 1'b1;
    else if((c_state == ST_START)&& i2c_set_pls)
        i2c_sdo <= 1'b1;
    else if((c_state == ST_START)&& i2c_sam_pls)
        i2c_sdo <= 1'b0;
    else if((c_state == ST_WRITE)&& i2c_set_pls)
        i2c_sdo <= i2c_tx_shift[23];
    else if((c_state == ST_ACK)&& i2c_set_pls &&(i2c_oper_byte_cnt!=i2c_oper_length))
        i2c_sdo <= 1'b0;
    else if((c_state == ST_ACK)&& i2c_set_pls &&(i2c_oper_byte_cnt==i2c_oper_length))
        i2c_sdo <= 1'b1;
    else if((c_state == ST_END)&& i2c_set_pls)
        i2c_sdo <= 1'b0;
    else if((c_state == ST_END)&& i2c_sam_pls)
        i2c_sdo <= 1'b1;
    else
        i2c_sdo <= i2c_sdo;

//i2c_dir
always @(posedge clk_100M or posedge rst_100M)
    if(rst_100M)
        i2c_dir <= 1'b1;
    else if(!competition_flag)
        i2c_dir <= 1'b0;
    else if(c_state == ST_READ)
        i2c_dir <= 1'b0;
    else if((c_state == ST_ACK)&&(i2c_oper_step<2'b11))
        i2c_dir <= 1'b0;
    else if((c_state == ST_ACK)&&(i2c_oper_step==2'b11)&&(i2c_oper_byte_cnt==16'd0))
        i2c_dir <= 1'b0;
    else
        i2c_dir <= 1'b1;

//Monitor
//i2c_wr_right_cnt
always @(posedge clk_100M or posedge rst_100M)
    if(rst_100M)
        i2c_wr_right_cnt <= 8'h00;
    else if(!i2c_enable)
        i2c_wr_right_cnt <= 8'h00;
    else if((c_state==ST_END)&&(n_state==ST_IDLE)&&(!i2c_oper_type)&& competition_flag)
        i2c_wr_right_cnt <= i2c_wr_right_cnt + 8'd1;
    else
        i2c_wr_right_cnt <= i2c_wr_right_cnt;

//i2c_wr_error_cnt
always @(posedge clk_100M or posedge rst_100M)
    if(rst_100M)
        i2c_wr_error_cnt <= 8'h00;
    else if(!i2c_enable)
        i2c_wr_error_cnt <= 8'h00;
    else if((c_state==ST_INFO)&&(n_state==ST_IDLE)&&(!i2c_oper_type))
        i2c_wr_error_cnt <= i2c_wr_error_cnt + 8'd1;
    else if((c_state==ST_ACK)&&(n_state==ST_IDLE)&&(!i2c_oper_type))
        i2c_wr_error_cnt <= i2c_wr_error_cnt + 8'd1;
    else
        i2c_wr_error_cnt <= i2c_wr_error_cnt;

//i2c_rd_right_cnt
always @(posedge clk_100M or posedge rst_100M)
    if(rst_100M)
        i2c_rd_right_cnt <= 8'h00;
    else if(!i2c_enable)
        i2c_rd_right_cnt <= 8'h00;
    else if((c_state==ST_END)&&(n_state==ST_IDLE)&& i2c_oper_type && competition_flag)
        i2c_rd_right_cnt <= i2c_rd_right_cnt + 8'd1;
    else
        i2c_rd_right_cnt <= i2c_rd_right_cnt;

//i2c_rd_error_cnt
always @(posedge clk_100M or posedge rst_100M)
    if(rst_100M)
        i2c_rd_error_cnt <= 8'h00;
    else if(!i2c_enable)
        i2c_rd_error_cnt <= 8'h00;
    else if((c_state==ST_INFO)&&(n_state==ST_IDLE)&& i2c_oper_type)
        i2c_rd_error_cnt <= i2c_rd_error_cnt + 8'd1;
    else if((c_state==ST_ACK)&&(n_state==ST_IDLE)&& i2c_oper_type)
        i2c_rd_error_cnt <= i2c_rd_error_cnt + 8'd1;
    else
        i2c_rd_error_cnt <= i2c_rd_error_cnt;

//i2c_rd_drop_cnt
always @(posedge clk_100M or posedge rst_100M)
    if(rst_100M)
        i2c_rd_drop_cnt <= 8'h00;
    else if(!i2c_enable)
        i2c_rd_drop_cnt <= 8'h00;
    else if((c_state==ST_INFO)&&(wait_cnt>=8'd2)&&(wait_cnt<=8'd5)&&(i2c_rx_unusedskew<16'd3))
        i2c_rd_drop_cnt <= i2c_rd_drop_cnt + 8'd1;
    else if((c_state==ST_ACK)&&(n_state==ST_ACK)&&(i2c_rx_unusedskew<i2c_oper_byte_cnt))
        i2c_rd_drop_cnt <= i2c_rd_drop_cnt + 8'd1;
    else
        i2c_rd_drop_cnt <= i2c_rd_drop_cnt;

//==================================MODULE END==================================

endmodule

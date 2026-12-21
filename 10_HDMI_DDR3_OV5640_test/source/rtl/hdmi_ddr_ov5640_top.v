`timescale 1ns / 1ps
`define UD #1
//cmos1、cmos2二选一，作为视频源输入
`define CMOS_1      //cmos1作为视频输入；
//`define CMOS_2      //cmos2作为视频输入；

module hdmi_ddr_ov5640_top#(
	parameter MEM_ROW_ADDR_WIDTH   = 15         ,
	parameter MEM_COL_ADDR_WIDTH   = 10         ,
	parameter MEM_BADDR_WIDTH      = 3          ,
	parameter MEM_DQ_WIDTH         =  32        ,
	parameter MEM_DQS_WIDTH        =  32/8
)(
	input                                sys_clk              ,//50Mhz
//OV5647
    output  [1:0]                        cmos_init_done       ,//OV5640寄存器初始化完成
    //coms1	
    inout                                cmos1_scl            ,//cmos1 i2c 
    inout                                cmos1_sda            ,//cmos1 i2c 
    input                                cmos1_vsync          ,//cmos1 vsync
    input                                cmos1_href           ,//cmos1 hsync refrence,data valid
    input                                cmos1_pclk           ,//cmos1 pxiel clock
    input   [7:0]                        cmos1_data           ,//cmos1 data
    output                               cmos1_reset          ,//cmos1 reset
    //coms2
    inout                                cmos2_scl            ,//cmos2 i2c 
    inout                                cmos2_sda            ,//cmos2 i2c 
    input                                cmos2_vsync          ,//cmos2 vsync
    input                                cmos2_href           ,//cmos2 hsync refrence,data valid
    input                                cmos2_pclk           ,//cmos2 pxiel clock
    input   [7:0]                        cmos2_data           ,//cmos2 data
    output                               cmos2_reset          ,//cmos2 reset
//DDR
    output                               mem_rst_n                 ,
    output                               mem_ck                    ,
    output                               mem_ck_n                  ,
    output                               mem_cke                   ,
    output                               mem_cs_n                  ,
    output                               mem_ras_n                 ,
    output                               mem_cas_n                 ,
    output                               mem_we_n                  ,
    output                               mem_odt                   ,
    output      [MEM_ROW_ADDR_WIDTH-1:0] mem_a                     ,
    output      [MEM_BADDR_WIDTH-1:0]    mem_ba                    ,
    inout       [MEM_DQ_WIDTH/8-1:0]     mem_dqs                   ,
    inout       [MEM_DQ_WIDTH/8-1:0]     mem_dqs_n                 ,
    inout       [MEM_DQ_WIDTH-1:0]       mem_dq                    ,
    output      [MEM_DQ_WIDTH/8-1:0]     mem_dm                    ,
    output reg                           heart_beat_led            ,
    output                               ddr_init_done             ,
//MS72xx       
    output                               rstn_out                  ,
    output                               iic_tx_scl                ,
    inout                                iic_tx_sda                ,
    output                               hdmi_int_led              ,//HDMI_OUT初始化完成
//HDMI_OUT
    output                               pix_clk                   ,//pixclk                           
    output     reg                       vs_out                    , 
    output     reg                       hs_out                    , 
    output     reg                       de_out                    ,
    output     reg[7:0]                  r_out                     , 
    output     reg[7:0]                  g_out                     , 
    output     reg[7:0]                  b_out        ,
    input                               key_in_up     ,
    input                               key_in_down    ,
    output reg                           led_significant_edge,
    input                               key_in_mode ,
    output reg                           led_mode_status, // 确保这个新 LED 输出也在这里
    input                               key_in_led ,   // 【新增：控制 LED 切换的按键】 
    output                               uart_tx 
);
/////////////////////////////////////////////////////////////////////////////////////
// ENABLE_DDR
    parameter CTRL_ADDR_WIDTH = MEM_ROW_ADDR_WIDTH + MEM_BADDR_WIDTH + MEM_COL_ADDR_WIDTH;//28
    parameter TH_1S = 27'd33000000;
/////////////////////////////////////////////////////////////////////////////////////
    reg  [15:0]                 rstn_1ms            ;
    wire                        cmos_scl            ;//cmos i2c clock
    wire                        cmos_sda            ;//cmos i2c data
    wire                        cmos_vsync          ;//cmos vsync
    wire                        cmos_href           ;//cmos hsync refrence,data valid
    wire                        cmos_pclk           ;//cmos pxiel clock
    wire   [7:0]                cmos_data           ;//cmos data
    wire                        cmos_reset          ;//cmos reset
    wire                        initial_en          ;
    wire[15:0]                  cmos1_d_16bit       ;
    wire                        cmos1_href_16bit    ;
    reg [7:0]                   cmos1_d_d0          ;
    reg                         cmos1_href_d0       ;
    reg                         cmos1_vsync_d0      ;
    wire                        cmos1_pclk_16bit    ;
    wire[15:0]                  cmos2_d_16bit       /*synthesis PAP_MARK_DEBUG="1"*/;
    wire                        cmos2_href_16bit    /*synthesis PAP_MARK_DEBUG="1"*/;
    reg [7:0]                   cmos2_d_d0          /*synthesis PAP_MARK_DEBUG="1"*/;
    reg                         cmos2_href_d0       /*synthesis PAP_MARK_DEBUG="1"*/;
    reg                         cmos2_vsync_d0      /*synthesis PAP_MARK_DEBUG="1"*/;
    wire                        cmos2_pclk_16bit    /*synthesis PAP_MARK_DEBUG="1"*/;
    wire[15:0]                  o_rgb565            ;
    wire                        pclk_in_test        ;    
    wire                        vs_in_test          ;
    wire                        de_in_test          ;
    wire[15:0]                  i_rgb565            ;
    wire                        de_re               ;
//axi bus   
    wire [CTRL_ADDR_WIDTH-1:0]  axi_awaddr                 ;
    wire                        axi_awuser_ap              ;
    wire [3:0]                  axi_awuser_id              ;
    wire [3:0]                  axi_awlen                  ;
    wire                        axi_awready                ;/*synthesis PAP_MARK_DEBUG="1"*/
    wire                        axi_awvalid                ;/*synthesis PAP_MARK_DEBUG="1"*/
    wire [MEM_DQ_WIDTH*8-1:0]   axi_wdata                  ;
    wire [MEM_DQ_WIDTH*8/8-1:0] axi_wstrb                  ;
    wire                        axi_wready                 ;/*synthesis PAP_MARK_DEBUG="1"*/
    wire [3:0]                  axi_wusero_id              ;
    wire                        axi_wusero_last            ;
    wire [CTRL_ADDR_WIDTH-1:0]  axi_araddr                 ;
    wire                        axi_aruser_ap              ;
    wire [3:0]                  axi_aruser_id              ;
    wire [3:0]                  axi_arlen                  ;
    wire                        axi_arready                ;/*synthesis PAP_MARK_DEBUG="1"*/
    wire                        axi_arvalid                ;/*synthesis PAP_MARK_DEBUG="1"*/
    wire [MEM_DQ_WIDTH*8-1:0]   axi_rdata                   /* synthesis syn_keep = 1 */;
    wire                        axi_rvalid                  /* synthesis syn_keep = 1 */;
    wire [3:0]                  axi_rid                    ;
    wire                        axi_rlast                  ;
    reg  [26:0]                 cnt                        ;
    reg  [15:0]                 cnt_1                      ;
    wire    [15:0]                    h_pos_o1                ;
    wire    [15:0]                    h_pos_o2                ;
    wire    [15:0]                    v_pos_o1                ;
    wire    [15:0]                    v_pos_o2                ;
    wire    [31:0]                      distance                ;
wire key_pulse_up;      // 阈值增加脉冲
wire key_pulse_down;    // 阈值减少脉冲
wire significant_edge_from_cmos;
parameter CLK_FREQ_HZ = 50_000_000; // 根据实际 pixel_clk 频率调整
parameter BLINK_FREQ_HZ = 1;        // 目标闪烁频率 1 Hz
localparam BLINK_MAX_COUNT = (CLK_FREQ_HZ / (2 * BLINK_FREQ_HZ)) - 1;
reg [24:0] blink_counter; // 计数器位宽根据 BLINK_MAX_COUNT 调整
reg        blink_out;     // 1 Hz 方波信号
wire key_pulse_down;    // 阈值减少脉冲
wire significant_edge_from_cmos;

// 【新增：图像处理模式状态机定义】
parameter MODE_WIDTH = 3; // 3位宽，最多支持 8 种状态
localparam [MODE_WIDTH-1:0] 
    MODE_RGB_ORIGINAL   = 3'd0, // 原始 RGB
    MODE_GRAYSCALE      = 3'd1, // 灰度化
    MODE_GAUSS_FILTER   = 3'd2, // 高斯滤波
    MODE_BINARY         = 3'd3, // 二值化
    MODE_SOBEL_GRAY     = 3'd4, // Sobel 灰度边缘
    MODE_SOBEL_RED_OVER = 3'd5; // Sobel 红色边缘叠加

reg [MODE_WIDTH-1:0] current_mode; // 当前图像处理模式

// 图像处理使能信号
reg  r_gray_en;
reg  r_gauss_en;
reg  r_binary_en;
reg  r_sobel_en;
reg  r_edge_overlay_en;

// 实例化 key_debounce 模块 (需要您的 key_debounce 模块定义)
// 假设 key_debounce 模块在您的库中可用
wire key_pulse_mode; // 【新增：模式切换脉冲】
wire key_pulse_led; // 【新增：LED 切换脉冲】

// ... (在 key_debounce 实例化部分，新增)

// -------------------------------------------------------------------------
key_debounce u_key_led_debounce (
    .clk        ( clk_25M ),
    .rst_n      ( rstn_out ),
    .key_in     ( key_in_led ),     // 使用新的顶层输入
    .key_out    ( /* unused */ ),
    .key_pulse  ( key_pulse_led ) // 单周期触发脉冲
);
// 阈值增加键消抖
key_debounce u_key_mode_debounce (
    .clk        ( clk_25M ),
    .rst_n      ( rstn_out ),
    .key_in     ( key_in_mode ), // 使用新的顶层输入
    .key_out    ( /* unused */ ),
    .key_pulse  ( key_pulse_mode ) // 单周期触发脉冲
);
key_debounce u_key_up_debounce (
    .clk        ( clk_25M ),       // 使用 25MHz 时钟
    .rst_n      ( rstn_out ),      // 使用全局复位信号
    .key_in     ( key_in_up ),     // 顶层按键输入
    .key_out    ( /* unused */ ),  // 电平信号这里不需要
    .key_pulse  ( key_pulse_up )   // 单周期触发脉冲
);
key_debounce u_key_down_debounce (
    .clk        ( clk_25M ),       // 使用 25MHz 时钟
    .rst_n      ( rstn_out ),      // 使用全局复位信号
    .key_in     ( key_in_down ),   // 顶层按键输入
    .key_out    ( /* unused */ ),  // 电平信号这里不需要
    .key_pulse  ( key_pulse_down ) // 单周期触发脉冲
);

/////////////////////////////////////////////////////////////////////////////////////
//PLL
    pll u_pll (
        .clkin1   (  sys_clk    ),//50MHz
        .clkout0  (  pix_clk    ),//37.125M 720P30
        .clkout1  (  cfg_clk    ),//10MHz
        .clkout2  (  clk_25M    ),//25M
        .pll_lock (  locked     )
    );

//配置7210
    ms72xx_ctl ms72xx_ctl(
        .clk             (  cfg_clk        ), //input       clk,
        .rst_n           (  rstn_out       ), //input       rstn,
        .init_over_tx    (  init_over_tx   ), //output      init_over,                                
        .init_over_rx    (  init_over_rx   ), //output      init_over,
        .iic_tx_scl      (  iic_tx_scl     ), //output      iic_scl,
        .iic_tx_sda      (  iic_tx_sda     ), //inout       iic_sda
        .iic_scl         (  iic_scl        ), //output      iic_scl,
        .iic_sda         (  iic_sda        )  //inout       iic_sda
    );
   assign    hdmi_int_led    =    init_over_tx; 
    
    always @(posedge cfg_clk)
    begin
    	if(!locked)
    	    rstn_1ms <= 16'd0;
    	else
    	begin
    		if(rstn_1ms == 16'h2710)
    		    rstn_1ms <= rstn_1ms;
    		else
    		    rstn_1ms <= rstn_1ms + 1'b1;
    	end
    end
    
    assign rstn_out = (rstn_1ms == 16'h2710);
// ... (原有代码)
    assign rstn_out = (rstn_1ms == 16'h2710);

// 【新增：图像处理状态机逻辑】
always @(posedge clk_25M or negedge rstn_out) begin // 使用 clk_25M 驱动状态机
    if (!rstn_out) begin
        current_mode <= MODE_RGB_ORIGINAL;
    end else if (key_pulse_mode) begin // 按下 key_in_up 切换到下一个状态
        case (current_mode)
            MODE_RGB_ORIGINAL:      current_mode <= MODE_GRAYSCALE;
            MODE_GRAYSCALE:         current_mode <= MODE_GAUSS_FILTER;
            MODE_GAUSS_FILTER:      current_mode <= MODE_BINARY;
            MODE_BINARY:            current_mode <= MODE_SOBEL_GRAY;
            MODE_SOBEL_GRAY:        current_mode <= MODE_SOBEL_RED_OVER;
            MODE_SOBEL_RED_OVER:    current_mode <= MODE_RGB_ORIGINAL; // 循环回到第一个状态
            default:                current_mode <= MODE_RGB_ORIGINAL;
        endcase
    end
end

// 【新增：根据状态驱动使能信号】
always @(*) begin
    // 默认关闭所有使能
    r_gray_en         = 1'b0;
    r_gauss_en        = 1'b0;
    r_binary_en       = 1'b0;
    r_sobel_en        = 1'b0;
    r_edge_overlay_en = 1'b0;
    
    case (current_mode)
        MODE_GRAYSCALE: begin // 1. 灰度化
            r_gray_en = 1'b1;
        end
        MODE_GAUSS_FILTER: begin // 2. 高斯滤波 (必须开启灰度化)
            r_gray_en = 1'b1;
            r_gauss_en = 1'b1;
        end
        MODE_BINARY: begin // 3. 二值化 (必须开启灰度化, 且通常在高斯滤波后进行)
            r_gray_en = 1'b1;
            r_gauss_en = 1'b1; 
            r_binary_en = 1'b1;
        end
        MODE_SOBEL_GRAY: begin // 4. Sobel 灰度边缘 (需要灰度、滤波、二值化)
            r_gray_en = 1'b1;
            r_gauss_en = 1'b1;
            r_binary_en = 1'b1; 
            r_sobel_en = 1'b1;
        end
        MODE_SOBEL_RED_OVER: begin // 5. Sobel 红色叠加 (需要 Sobel 逻辑)
            r_gray_en = 1'b1;
            r_gauss_en = 1'b1;
            r_binary_en = 1'b1;
            r_sobel_en = 1'b1;
            r_edge_overlay_en = 1'b1;
        end
        default: begin // 0. 原始 RGB (所有使能都关闭)
            // 保持所有 r_*_en 为 0
        end
    endcase
end
// ... (接续您之前的状态机逻辑)

// 假设我们使用 tx_busy 信号来推导 tx_done 脉冲
// tx_done 脉冲在 tx_busy 从高电平变为低电平的下一个 clk_25M 时钟周期产生
reg tx_busy_d0;
always @(posedge clk_25M or negedge rstn_out) begin
    if (!rstn_out)
        tx_busy_d0 <= 1'b0;
    else
        tx_busy_d0 <= tx_busy;
end
assign tx_done = tx_busy_d0 & (~tx_busy);


// --- 实例化 uart_tx 模块 ---
// 它将负责将 tx_byte 串行化，并通过 uart_tx 端口发送出去。
// BPS_NUM = 217 对应 clk_25M 和 115200 bps
uart_tx #(
    .BPS_NUM ( UART_BPS_NUM ) 
) u_coordinate_sender (
    .clk      ( clk_25M ),        // 使用 25MHz 时钟驱动 UART 逻辑
    .rst_n    ( rstn_out ),       // 使用全局复位信号
    .tx_data  ( tx_byte ),        // 来自状态机的 8 位数据
    .tx_pluse ( tx_start ),       // 来自状态机的发送启动脉冲
    .uart_tx  ( uart_tx ),        // 连接到顶层输出端口
    .tx_busy  ( tx_busy )         // 连接到状态机需要的 tx_busy 信号
    // 注意：如果您的 uart_tx 模块没有 rst_n 端口，请删除这行。
);
// 1. 闪烁信号生成 (生成一个 1 Hz 的方波信号 blink_out)
always @(posedge pix_clk or negedge rstn_out) begin // 【修正】使用 pix_clk 和 rstn_out
    if (!rstn_out) begin // 【修正】使用 rstn_out
        blink_counter <= 0;
        blink_out <= 1'b0;
    end else if (blink_counter == BLINK_MAX_COUNT) begin
        blink_counter <= 0;
        blink_out <= ~blink_out; // 翻转输出，实现闪烁
    end else begin
        blink_counter <= blink_counter + 1'b1;
    end
end

// 2. LED 控制逻辑 (组合边缘显著标志和闪烁信号)
always @(posedge pix_clk or negedge rstn_out) begin // 【修正】使用 pix_clk 和 rstn_out
    if (!rstn_out) begin // 【修正】使用 rstn_out
        led_significant_edge <= 1'b0;
    end else begin
        if (significant_edge_from_cmos == 1'b1) begin
            // 边缘显著时，LED跟随 1Hz 信号闪烁
            led_significant_edge <= blink_out;
        end else begin
            // 不显著时，LED熄灭
            led_significant_edge <= 1'b0;
        end
    end
end
//配置CMOS///////////////////////////////////////////////////////////////////////////////////
//OV5640 register configure enable    
    power_on_delay	power_on_delay_inst(
    	.clk_50M                 (sys_clk        ),//input
    	.reset_n                 (1'b1           ),//input	
    	.camera1_rstn            (cmos1_reset    ),//output
    	.camera2_rstn            (cmos2_reset    ),//output	
    	.camera_pwnd             (               ),//output
    	.initial_en              (initial_en     ) //output		
    );
//CMOS1 Camera 
    reg_config	coms1_reg_config(
    	.clk_25M                 (clk_25M            ),//input
    	.camera_rstn             (cmos1_reset        ),//input
    	.initial_en              (initial_en         ),//input		
    	.i2c_sclk                (cmos1_scl          ),//output
    	.i2c_sdat                (cmos1_sda          ),//inout
    	.reg_conf_done           (cmos_init_done[0]  ),//output config_finished
    	.reg_index               (                   ),//output reg [8:0]
    	.clock_20k               (                   ) //output reg
    );

//CMOS2 Camera 
    reg_config	coms2_reg_config(
    	.clk_25M                 (clk_25M            ),//input
    	.camera_rstn             (cmos2_reset        ),//input
    	.initial_en              (initial_en         ),//input		
    	.i2c_sclk                (cmos2_scl          ),//output
    	.i2c_sdat                (cmos2_sda          ),//inout
    	.reg_conf_done           (cmos_init_done[1]  ),//output config_finished
    	.reg_index               (                   ),//output reg [8:0]
    	.clock_20k               (                   ) //output reg
    );
//CMOS 8bit转16bit///////////////////////////////////////////////////////////////////////////////////
//CMOS1
    always@(posedge cmos1_pclk)
        begin
            cmos1_d_d0        <= cmos1_data    ;
            cmos1_href_d0     <= cmos1_href    ;
            cmos1_vsync_d0    <= cmos1_vsync   ;
        end

    cmos_8_16bit cmos1_8_16bit(
    	.pclk           (cmos1_pclk       ),//input
    	.rst_n          (cmos_init_done[0]),//input
    	.pdata_i        (cmos1_d_d0       ),//input[7:0]
    	.de_i           (cmos1_href_d0    ),//input
    	.vs_i           (cmos1_vsync_d0    ),//input
    	.gray_en        (r_gray_en),       // 【修改】
        .gauss_en       (r_gauss_en),      // 【修改】
        .binary_en      (r_binary_en),     // 【修改】
        .sobel_en       (r_sobel_en),      // 【修改】
        .edge_overlay_en(r_edge_overlay_en),// 【修改】
    	.pixel_clk      (cmos1_pclk_16bit ),//output
    	.pdata_o        (cmos1_d_16bit    ),//output[15:0]
    	.de_o           (cmos1_href_16bit ), //output
    .key_thresh_up  (key_pulse_up),
    .key_thresh_down(key_pulse_down)
    );
//CMOS2
    always@(posedge cmos2_pclk)
        begin
            cmos2_d_d0        <= cmos2_data    ;
            cmos2_href_d0     <= cmos2_href    ;
            cmos2_vsync_d0    <= cmos2_vsync   ;
        end

    cmos_8_16bit cmos2_8_16bit(
    	.pclk           (cmos2_pclk       ),//input
    	.rst_n          (cmos_init_done[1]),//input
    	.pdata_i        (cmos2_d_d0       ),//input[7:0]
    	.de_i           (cmos2_href_d0    ),//input
    	.vs_i           (cmos2_vsync_d0    ),//input
    	
    	.pixel_clk      (cmos2_pclk_16bit ),//output
    	.pdata_o        (cmos2_d_16bit    ),//output[15:0]
    	.de_o           (cmos2_href_16bit ), //output
    .significant_edge_o(significant_edge_from_cmos)
    );
wire bin_rst_n = cmos_init_done[0] & cmos_init_done[1]; // 两个都初始化完成才释放复位

binocular_distance binocular_distance (
    .clk                 (cmos1_pclk_16bit) ,   // 时钟信号：使用 CMOS1 的 16bit 像素时钟
    .rst_n               (bin_rst_n) ,          // 复位信号：等待两个 CMOS 都初始化完成
    .x_left              (h_pos_o1) ,           // 左图缺陷x坐标
    .x_right            (h_pos_o2)  ,          // 右图缺陷x坐标
    .coord_valid         (1'b1),               // 坐标有效信号 (注意: 这里的 1'b1 可能需要根据实际的 h_pos_o 的有效信号来驱动)
    .distance            (distance),                     // 计算出的距离（输出）
    .distance_valid      ()                      // 距离有效信号（输出）
);
// ... (在信号声明区添加)
wire [31:0] x_offset_wire;
wire [31:0] y_offset_wire;
wire xy_valid_wire;
// ... (在信号声明区添加)
wire tx_busy; // 新增：UART发送忙信号
wire tx_done; // 新增：UART发送完成脉冲

// ... (在 xy_offset_calculator 实例化处修改)

xy_offset_calculator xy_offset_calculator (
    .clk                 (cmos1_pclk_16bit) ,   // 时钟信号：使用 CMOS1 的 16bit 像素时钟
    .rst_n               (bin_rst_n) ,          // 复位信号：等待两个 CMOS 都初始化完成
    .u_obj                (h_pos_o1),      // 物品中心u坐标（图像像素，定点数）
    .v_obj                (v_pos_o1),      // 物品中心v坐标（图像像素，定点数）
    .z_dist                (distance),     // 物距（物品到摄像头的垂直距离，mm，定点数）
    .x_offset            (x_offset_wire),   // x方向实际偏移量（mm，定点数） <--- 捕获
    .y_offset                (y_offset_wire),   // y方向实际偏移量（mm，定点数） <--- 捕获
    .valid                (xy_valid_wire)     // 输出有效信号（x/y偏移均有效） <--- 捕获
);

//输入视频源选择//////////////////////////////////////////////////////////////////////////////////////////
`ifdef CMOS_1
assign     pclk_in_test    =    cmos1_pclk_16bit    ;
assign     vs_in_test      =    cmos1_vsync_d0      ;
assign     de_in_test      =    cmos1_href_16bit    ;
assign     i_rgb565        =    {cmos1_d_16bit[4:0],cmos1_d_16bit[10:5],cmos1_d_16bit[15:11]};//{r,g,b}
`elsif CMOS_2
assign     pclk_in_test    =    cmos2_pclk_16bit    ;
assign     vs_in_test      =    cmos2_vsync_d0      ;
assign     de_in_test      =    cmos2_href_16bit    ;
assign     i_rgb565        =    {cmos2_d_16bit[4:0],cmos2_d_16bit[10:5],cmos2_d_16bit[15:11]};//{r,g,b}
`endif
//////////////////////////////////////////////////////////////////////////////////////////////////////////
//修改ddr读写模块v1
    fram_buf fram_buf(
        .ddr_clk        (  core_clk             ),//input                         ddr_clk,
        .ddr_rstn       (  ddr_init_done        ),//input                         ddr_rstn,
        //data_in                                  
        .vin_clk        (  pclk_in_test         ),//input                         vin_clk,
        .wr_fsync       (  vs_in_test           ),//input                         wr_fsync,
        .wr_en          (  de_in_test           ),//input                         wr_en,
        .wr_data        (  i_rgb565             ),//input  [15 : 0]  wr_data,
        //data_out
        .vout_clk       (  pix_clk              ),//input                         vout_clk,
        .rd_fsync       (  vs_o               ),//input                         rd_fsync,
        .rd_en          (  de_re                ),//input                         rd_en,
        .vout_de        (  de_o               ),//output                        vout_de,
        .vout_data      (  o_rgb565             ),//output [PIX_WIDTH- 1'b1 : 0]  vout_data,
        .init_done      (  init_done            ),//output reg                    init_done,
        //axi bus
        .axi_awaddr     (  axi_awaddr           ),// output[27:0]
        .axi_awid       (  axi_awuser_id        ),// output[3:0]
        .axi_awlen      (  axi_awlen            ),// output[3:0]
        .axi_awsize     (                       ),// output[2:0]
        .axi_awburst    (                       ),// output[1:0]
        .axi_awready    (  axi_awready          ),// input
        .axi_awvalid    (  axi_awvalid          ),// output               
        .axi_wdata      (  axi_wdata            ),// output[255:0]
        .axi_wstrb      (  axi_wstrb            ),// output[31:0]
        .axi_wlast      (  axi_wusero_last      ),// input
        .axi_wvalid     (                       ),// output
        .axi_wready     (  axi_wready           ),// input
        .axi_bid        (  4'd0                 ),// input[3:0]
        .axi_araddr     (  axi_araddr           ),// output[27:0]
        .axi_arid       (  axi_aruser_id        ),// output[3:0]
        .axi_arlen      (  axi_arlen            ),// output[3:0]
        .axi_arsize     (                       ),// output[2:0]
        .axi_arburst    (                       ),// output[1:0]
        .axi_arvalid    (  axi_arvalid          ),// output
        .axi_arready    (  axi_arready          ),// input
        .axi_rready     (                       ),// output
        .axi_rdata      (  axi_rdata            ),// input[255:0]
        .axi_rvalid     (  axi_rvalid           ),// input
        .axi_rlast      (  axi_rlast            ),// input
        .axi_rid        (  axi_rid              ) // input[3:0]         
    );

     always@(posedge pix_clk) begin
        r_out<={o_rgb565[15:11],3'b0   };
        g_out<={o_rgb565[10:5],2'b0    };
        b_out<={o_rgb565[4:0],3'b0     }; 
        vs_out<=vs_o;
        hs_out<=hs_o;
        de_out<=de_o;
     end
/////////////////////////////////////////////////////////////////////////////////////
//产生visa时序 
     sync_vg sync_vg(                            
        .clk            (  pix_clk              ),//input                   clk,                                 
        .rstn           (  init_done            ),//input                   rstn,                            
        .vs_out         (  vs_o                 ),//output reg              vs_out,                                                                                                                                      
        .hs_out         (  hs_o                 ),//output reg              hs_out,            
        .de_out         (                       ),//output reg              de_out, 
        .de_re          (  de_re                )    
    );  
////////////////////////////////////////////////////////////////////////////////////////////
//ddr    
        DDR3_50H u_DDR3_50H (
             .ref_clk                   (sys_clk            ),
             .resetn                    (rstn_out           ),// input
             .ddr_init_done             (ddr_init_done      ),// output
             .ddrphy_clkin              (core_clk           ),// output
             .pll_lock                  (pll_lock           ),// output

             .axi_awaddr                (axi_awaddr         ),// input [27:0]
             .axi_awuser_ap             (1'b0               ),// input
             .axi_awuser_id             (axi_awuser_id      ),// input [3:0]
             .axi_awlen                 (axi_awlen          ),// input [3:0]
             .axi_awready               (axi_awready        ),// output
             .axi_awvalid               (axi_awvalid        ),// input
             .axi_wdata                 (axi_wdata          ),
             .axi_wstrb                 (axi_wstrb          ),// input [31:0]
             .axi_wready                (axi_wready         ),// output
             .axi_wusero_id             (                   ),// output [3:0]
             .axi_wusero_last           (axi_wusero_last    ),// output
             .axi_araddr                (axi_araddr         ),// input [27:0]
             .axi_aruser_ap             (1'b0               ),// input
             .axi_aruser_id             (axi_aruser_id      ),// input [3:0]
             .axi_arlen                 (axi_arlen          ),// input [3:0]
             .axi_arready               (axi_arready        ),// output
             .axi_arvalid               (axi_arvalid        ),// input
             .axi_rdata                 (axi_rdata          ),// output [255:0]
             .axi_rid                   (axi_rid            ),// output [3:0]
             .axi_rlast                 (axi_rlast          ),// output
             .axi_rvalid                (axi_rvalid         ),// output

             .apb_clk                   (1'b0               ),// input
             .apb_rst_n                 (1'b1               ),// input
             .apb_sel                   (1'b0               ),// input
             .apb_enable                (1'b0               ),// input
             .apb_addr                  (8'b0               ),// input [7:0]
             .apb_write                 (1'b0               ),// input
             .apb_ready                 (                   ), // output
             .apb_wdata                 (16'b0              ),// input [15:0]
             .apb_rdata                 (                   ),// output [15:0]
             .apb_int                   (                   ),// output

             .mem_rst_n                 (mem_rst_n          ),// output
             .mem_ck                    (mem_ck             ),// output
             .mem_ck_n                  (mem_ck_n           ),// output
             .mem_cke                   (mem_cke            ),// output
             .mem_cs_n                  (mem_cs_n           ),// output
             .mem_ras_n                 (mem_ras_n          ),// output
             .mem_cas_n                 (mem_cas_n          ),// output
             .mem_we_n                  (mem_we_n           ),// output
             .mem_odt                   (mem_odt            ),// output
             .mem_a                     (mem_a              ),// output [14:0]
             .mem_ba                    (mem_ba             ),// output [2:0]
             .mem_dqs                   (mem_dqs            ),// inout [3:0]
             .mem_dqs_n                 (mem_dqs_n          ),// inout [3:0]
             .mem_dq                    (mem_dq             ),// inout [31:0]
             .mem_dm                    (mem_dm             ),// output [3:0]
             //debug
             .debug_data                (                   ),// output [135:0]
             .debug_slice_state         (                   ),// output [51:0]
             .debug_calib_ctrl          (                   ),// output [21:0]
             .ck_dly_set_bin            (                   ),// output [7:0]
             .force_ck_dly_en           (1'b0               ),// input
             .force_ck_dly_set_bin      (8'h05              ),// input [7:0]
             .dll_step                  (                   ),// output [7:0]
             .dll_lock                  (                   ),// output
             .init_read_clk_ctrl        (2'b0               ),// input [1:0]
             .init_slip_step            (4'b0               ),// input [3:0]
             .force_read_clk_ctrl       (1'b0               ),// input
             .ddrphy_gate_update_en     (1'b0               ),// input
             .update_com_val_err_flag   (                   ),// output [3:0]
             .rd_fake_stop              (1'b0               ) // input
       );
/////////////////////////////////////////////////////////////////////////////////////
// 【新增：UART 坐标数据发送逻辑】
/////////////////////////////////////////////////////////////////////////////////////
// 针对 clk_25M (25MHz) 和 115200 bps 的参数设置
localparam UART_BPS_NUM      = 16'd217; 

// --- 状态机信号 ---
reg  [31:0]                  data_to_send;       // 32位数据：distance, x_offset, y_offset
reg  [7:0]                   tx_byte;            // UART 待发送的 8 位数据
reg                          tx_start;           // 启动 UART 发送的脉冲信号
reg  [1:0]                   byte_cnt;           // 32位数据拆分为 4 个字节的计数器 (0~3)
// 请确保将以下代码插入到您现有的 // --- 状态机信号 --- 之后，心跳信号之前

// --- 状态机定义 ---
parameter MODE_WIDTH_TX = 3; 
localparam [MODE_WIDTH_TX-1:0] 
    TX_IDLE     = 3'd0, 
    TX_START_Z  = 3'd1, 
    TX_SEND_Z   = 3'd2, 
    TX_START_X  = 3'd3, 
    TX_SEND_X   = 3'd4, 
    TX_START_Y  = 3'd5, 
    TX_SEND_Y   = 3'd6, 
    TX_DONE_WAIT= 3'd7; 

reg  [MODE_WIDTH_TX-1:0]     tx_state;

// --- 数据发送状态机 (由 clk_25M 驱动) ---
always @(posedge clk_25M or negedge rstn_out) begin 
    if (!rstn_out) begin
        tx_state     <= TX_IDLE;
        tx_start     <= 1'b0;
        byte_cnt     <= 2'd0;
        data_to_send <= 32'd0;
    end else begin
        tx_start <= 1'b0; // 默认不启动发送
        
        case (tx_state)
            TX_IDLE: begin
                if (xy_valid_wire) begin // 使用 xy_offset_calculator 的有效信号作为触发
                    tx_state     <= TX_START_Z;
                end
            end

            TX_START_Z: begin
                data_to_send <= distance;
                byte_cnt     <= 2'd0;
                tx_start     <= 1'b1; 
                tx_state     <= TX_SEND_Z;
            end
            
            TX_SEND_Z: begin
                if (tx_done) begin 
                    if (byte_cnt == 2'd3) tx_state <= TX_START_X;
                    else begin byte_cnt <= byte_cnt + 1'b1; tx_start <= 1'b1; end
                end
            end

            TX_START_X: begin
                data_to_send <= x_offset_wire;
                byte_cnt     <= 2'd0;
                tx_start     <= 1'b1; 
                tx_state     <= TX_SEND_X;
            end

            TX_SEND_X: begin
                if (tx_done) begin
                    if (byte_cnt == 2'd3) tx_state <= TX_START_Y;
                    else begin byte_cnt <= byte_cnt + 1'b1; tx_start <= 1'b1; end
                end
            end
            
            TX_START_Y: begin
                data_to_send <= y_offset_wire;
                byte_cnt     <= 2'd0;
                tx_start     <= 1'b1; 
                tx_state     <= TX_SEND_Y;
            end

            TX_SEND_Y: begin
                if (tx_done) begin
                    if (byte_cnt == 2'd3) tx_state <= TX_DONE_WAIT;
                    else begin byte_cnt <= byte_cnt + 1'b1; tx_start <= 1'b1; end
                end
            end
            
            TX_DONE_WAIT: begin
                tx_state <= TX_IDLE;
            end

            default: tx_state <= TX_IDLE;
        endcase
    end
end

// --- 数据选择逻辑：将 32 位数据的高/低字节给 UART (大端模式) ---
always @(*) begin
    case (byte_cnt)
        2'd0: tx_byte = data_to_send[31:24]; // MSB
        2'd1: tx_byte = data_to_send[23:16];
        2'd2: tx_byte = data_to_send[15:8];
        2'd3: tx_byte = data_to_send[7:0];   // LSB
        default: tx_byte = 8'h00;
    endcase
end

//心跳信号
// ---------------------- 新增：按键控制 LED 状态切换 ----------------------
// 使用 key_pulse_led 脉冲驱动 led_mode_status 状态翻转
always @(posedge clk_25M or negedge rstn_out) begin
    if (!rstn_out) begin
        // 复位时灯灭
        led_mode_status <= 1'b0;
    end else if (key_pulse_led) begin // 【修正：使用新的按键脉冲】
        // 当 key_pulse_led 为高电平（单周期脉冲）时，翻转 LED 状态
        led_mode_status <= ~led_mode_status;
    end
end
     always@(posedge core_clk) begin
        if (!ddr_init_done)
            cnt <= 27'd0;
        else if ( cnt >= TH_1S )
            cnt <= 27'd0;
        else
            cnt <= cnt + 27'd1;
     end

     always @(posedge core_clk)
        begin
        if (!ddr_init_done)
            heart_beat_led <= 1'd1;
        else if ( cnt >= TH_1S )
            heart_beat_led <= ~heart_beat_led;
    end
endmodule

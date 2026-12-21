`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////////
// Company: Meyesemi 
// Engineer: Will
// 
// Create Date: 2023-03-17  
// Module Name: cmos_8_16bit
// Description: 8bit转16bit RGB565 + 灰度化 + 3x3高斯滤波 + 二值化 + Sobel边缘检测（中心640x320区域边缘叠加）
// Revision: 2.0 - 修复中心区域显示问题，优化坐标同步和延迟匹配
//////////////////////////////////////////////////////////////////////////////////

module cmos_8_16bit(
    input                  pclk        ,   // 像素时钟
    input                  rst_n       ,   // 复位信号（低有效）
    input                  de_i        ,   // 输入数据有效信号
    input        [7:0]     pdata_i     ,   // 输入8bit数据
    input                  vs_i        ,   // 场同步信号（高有效，新帧开始）
    input                  gray_en     ,   // 灰度化使能
    input                  gauss_en    ,   // 高斯滤波使能
    input                  binary_en   ,   // 二值化使能
    input                  sobel_en    ,   // Sobel边缘检测使能
    input                  edge_overlay_en, // 红色边缘叠加使能

    output                 pixel_clk   ,   // 输出像素时钟
    output reg             de_o        ,   // 输出数据有效信号
    output reg   [15:0]    pdata_o ,    // 输出16bit数据
    input                  key_thresh_up,   // 二值化阈值增加
    input                  key_thresh_down, // 二值化阈值减少
    input                  key_sobel_thresh_up, // Sobel阈值增加
    input                  key_sobel_thresh_down, // Sobel阈值减少
    output reg             significant_edge_o,

    // 调试信号（可选，用于验证坐标）
    output [10:0] debug_h_count,
    output [10:0] debug_v_count,
    output        debug_in_center
); 

// ---------------------- 核心参数（重点修正） ----------------------
// 图像分辨率（必须与实际输入匹配）
localparam IMG_WIDTH  = 11'd1280;  // 实际图像宽度
localparam IMG_HEIGHT = 11'd720;   // 实际图像高度
// 中心区域参数（640x320）
localparam CENTER_WIDTH  = 11'd640;
localparam CENTER_HEIGHT = 11'd360;
// 中心区域坐标计算（确保整数居中）
localparam CENTER_X_START = (IMG_WIDTH - CENTER_WIDTH)  / 2;  // 320
localparam CENTER_X_END   = CENTER_X_START + CENTER_WIDTH - 1;  // 320+639=959
localparam CENTER_Y_START = (IMG_HEIGHT - CENTER_HEIGHT) / 2;  // 200
localparam CENTER_Y_END   = CENTER_Y_START + CENTER_HEIGHT - 1;  // 200+319=519

// ---------------------- 内部信号定义 ----------------------
// 数据拼接相关
reg             de_out1          ;
reg [15:0]      pdata_out1       ;   // 拼接后的16bit RGB565
reg [1:0]       cnt              ;   // 拼接计数（0/1）
wire            pclk_IOCLKBUF   ;
reg             vs_i_reg         ;
reg             enble            ;
reg [7:0]       pdata_i_reg      ;
reg             de_i_r, de_i_r1  ;

// 坐标计数（修正同步逻辑）
reg [10:0]      h_count;          // 列计数器（0~IMG_WIDTH-1）
reg [10:0]      v_count;          // 行计数器（0~IMG_HEIGHT-1）
reg [10:0]      h_count_pipe[0:7];// 坐标流水线（增加延迟匹配）
reg [10:0]      v_count_pipe[0:7];
wire            de_i_sync;        // 同步到pixel_clk的de_i

// 灰度化相关
reg [15:0]      pdata_gray       ;
reg             gray_en_sync1    ;
reg             gray_en_sync2    ;
wire [4:0]      r, b;
wire [5:0]      g;
wire [7:0]      r_ext, g_ext, b_ext;
wire [15:0]     y_temp;
wire [7:0]      y;

// 高斯滤波相关
reg [15:0]      data_before_gauss;
reg             de_before_gauss   ;
reg [7:0]       gray_8bit        ;
reg             gauss_en_sync1    ;
reg             gauss_en_sync2    ;
reg [7:0]       row_buf0 [0:1]    ;
reg [7:0]       row_buf1 [0:1]    ;
reg [7:0]       row_buf2 [0:1]    ;
reg [7:0]       w00, w01, w02, w10, w11, w12, w20, w21, w22;
reg [15:0]      gauss_sum         ;
reg [7:0]       gauss_8bit        ;
reg [15:0]      pdata_gauss       ;
reg             de_gauss1, de_gauss2;

// 二值化相关
reg [15:0]      data_before_binary;
reg             de_before_binary   ;
reg [7:0]       binary_8bit        ;
reg [15:0]      pdata_binary       ;
reg             binary_en_sync1    ;
reg             binary_en_sync2    ;
reg             de_binary1         ;

// Sobel边缘检测相关
reg             sobel_en_sync1    ;
reg             sobel_en_sync2    ;
reg             edge_overlay_en_sync1;
reg             edge_overlay_en_sync2;
reg [15:0]      data_before_sobel  ;
reg             de_before_sobel    ;
reg [7:0]       sobel_row_buf0 [0:1];
reg [7:0]       sobel_row_buf1 [0:1];
reg [7:0]       sobel_row_buf2 [0:1];
reg [7:0]       s00, s01, s02, s10, s11, s12, s20, s21, s22;
reg signed [10:0] gx, gy          ;
reg [10:0]       sobel_mag        ;
reg [7:0]        sobel_8bit       ;
wire             edge_detected    ;
reg [15:0]       pdata_sobel_gray  ;
reg [15:0]       pdata_sobel_red   ;
reg [15:0]       pdata_sobel_final ;
reg              de_sobel1, de_sobel2, de_sobel3, de_sobel4;  // 增加延迟级

// 原始图像数据流水线（匹配Sobel总延迟）
reg [15:0]      original_data_pipe [0:7];  // 增加延迟深度
reg             de_original_pipe  [0:7];

// 输出选择相关
reg [15:0]      pdata_out2        ;
reg [15:0]      pdata_out3        ;
reg             de_out2, de_out3  ;

// 阈值相关
reg [7:0]       binary_threshold = 8'd128;
reg [7:0]       sobel_threshold = 8'd64;
localparam THRESH_STEP = 8'd4;

// 显著边缘判断相关
localparam COUNT_WIDTH = 21;
localparam [COUNT_WIDTH-1:0] EDGE_COUNT_THRESHOLD = 21'd10; 
reg [COUNT_WIDTH-1:0] edge_pixel_count;
reg [COUNT_WIDTH-1:0] edge_count_reg;
reg                   vs_i_d1;
wire                  frame_end_detect;

// ---------------------- 关键修正：坐标计数逻辑 ----------------------
// 将de_i同步到pixel_clk域（解决跨时钟域问题）
reg [1:0] de_sync_pipe;
always @(posedge pixel_clk or negedge rst_n) begin
    if (!rst_n) begin
        de_sync_pipe <= 2'b00;
    end else begin
        de_sync_pipe <= {de_sync_pipe[0], de_i};  // 两级同步
    end
end
assign de_i_sync = de_sync_pipe[1];  // 同步后的有效信号

// 列计数器（基于同步后的de_i_sync，确保与实际像素对齐）
always @(posedge pixel_clk or negedge rst_n) begin
    if (!rst_n) begin
        h_count <= 11'd0;
    end else if (vs_i) begin  // 场同步时强制复位（新帧开始）
        h_count <= 11'd0;
    end else if (de_i_sync) begin  // 数据有效时计数
        h_count <= (h_count == IMG_WIDTH - 1) ? 11'd0 : h_count + 1'b1;
    end
    // 无效时保持计数（避免中间断连）
end

// 行计数器（基于列计数溢出，确保每行准确计数）
always @(posedge pixel_clk or negedge rst_n) begin
    if (!rst_n) begin
        v_count <= 11'd0;
    end else if (vs_i) begin  // 场同步复位
        v_count <= 11'd0;
    end else if (de_i_sync && h_count == IMG_WIDTH - 1) begin  // 行结束条件
        v_count <= (v_count == IMG_HEIGHT - 1) ? 11'd0 : v_count + 1'b1;
    end
end

// 坐标流水线（关键修正：匹配Sobel+数据路径总延迟）
integer i;
always @(posedge pixel_clk or negedge rst_n) begin
    if (!rst_n) begin
        for(i = 0; i < 8; i = i + 1) begin
            h_count_pipe[i] <= 11'd0;
            v_count_pipe[i] <= 11'd0;
        end
    end else begin
        h_count_pipe[0] <= h_count;
        v_count_pipe[0] <= v_count;
        // 8级延迟：匹配原始数据流水线(8级) + Sobel处理延迟
        for(i = 1; i < 8; i = i + 1) begin
            h_count_pipe[i] <= h_count_pipe[i-1];
            v_count_pipe[i] <= v_count_pipe[i-1];
        end
    end
end

// 中心区域判断（基于延迟后的坐标，确保与当前像素匹配）
wire in_center_region = (h_count_pipe[7] >= CENTER_X_START) && 
                        (h_count_pipe[7] <= CENTER_X_END) && 
                        (v_count_pipe[7] >= CENTER_Y_START) && 
                        (v_count_pipe[7] <= CENTER_Y_END);

// ---------------------- 数据拼接逻辑（修正有效信号） ----------------------
always @(posedge pclk) begin
    vs_i_reg <= vs_i ;
end

always @(posedge pclk) begin
    if(!rst_n)
        enble <= 1'b0;
    else if(!vs_i_reg && vs_i)  // 场同步上升沿使能
        enble <= 1'b1;
end

// 时钟缓冲与分频（保持不变）
GTP_IOCLKBUF #(.GATE_EN("FALSE")) u_GTP_IOCLKBUF (
    .CLKOUT(pclk_IOCLKBUF), .CLKIN(pclk), .DI(enble)
);

GTP_IOCLKDIV #(.GRS_EN("TRUE"), .DIV_FACTOR("2")) u_GTP_IOCLKDIV (
    .CLKDIVOUT(pixel_clk), .CLKIN(pclk_IOCLKBUF), .RST_N(enble)
);

// 拼接计数（基于de_i，确保与输入同步）
always @(posedge pclk) begin
    if(!rst_n)
        cnt <= 2'b0;
    else if(de_i && cnt == 2'd1)
        cnt <= 2'b0;
    else if(de_i)
        cnt <= cnt + 1'b1;
end

always @(posedge pclk) begin
    if(!rst_n)
        pdata_i_reg <= 8'b0;
    else if(de_i)
        pdata_i_reg <= pdata_i;
end

always @(posedge pclk) begin
    if(!rst_n)
        pdata_out1 <= 16'b0;
    else if(de_i && cnt == 2'd1)
        pdata_out1 <= {pdata_i_reg, pdata_i};  // 拼接RGB565
end

// 修正de_out1生成（与拼接数据严格同步）
always @(posedge pclk) begin
    if(!rst_n)
        de_out1 <= 1'b0;
    else
        de_out1 <= (de_i && cnt == 2'd1);  // 仅在第二个字节有效时置位
end

// ---------------------- 灰度化处理（保持不变） ----------------------
assign r = pdata_out1[15:11];
assign g = pdata_out1[10:5];
assign b = pdata_out1[4:0];
assign r_ext = {r, 3'b000};
assign g_ext = {g, 2'b00};
assign b_ext = {b, 3'b000};
assign y_temp = 77*r_ext + 150*g_ext + 29*b_ext;
assign y = y_temp[15:8];

always @(posedge pixel_clk) begin
    if(!rst_n)
        pdata_gray <= 16'b0;
    else
        pdata_gray <= {y[7:3], y[7:2], y[7:3]};
end

always @(posedge pixel_clk) begin
    gray_en_sync1 <= gray_en;
    gray_en_sync2 <= gray_en_sync1;
end

always @(posedge pixel_clk) begin
    data_before_gauss <= gray_en_sync2 ? pdata_gray : pdata_out1;
    de_before_gauss   <= de_out1;
    gray_8bit         <= y;
end

// ---------------------- 高斯滤波（保持不变） ----------------------
always @(posedge pixel_clk) begin
    gauss_en_sync1 <= gauss_en;
    gauss_en_sync2 <= gauss_en_sync1;
end

always @(posedge pixel_clk) begin
    if(!rst_n) begin
        row_buf0[0] <= 8'b0; row_buf0[1] <= 8'b0;
        row_buf1[0] <= 8'b0; row_buf1[1] <= 8'b0;
        row_buf2[0] <= 8'b0; row_buf2[1] <= 8'b0;
    end else if(de_before_gauss) begin
        row_buf0[1] <= row_buf0[0];
        row_buf0[0] <= gray_8bit;
        row_buf1[1] <= row_buf1[0];
        row_buf1[0] <= row_buf0[1];
        row_buf2[1] <= row_buf2[0];
        row_buf2[0] <= row_buf1[1];
    end
end

always @(posedge pixel_clk) begin
    if(de_before_gauss) begin
        w00 <= row_buf0[1];
        w01 <= row_buf0[0];
        w02 <= row_buf0[0];
        w10 <= row_buf1[1];
        w11 <= row_buf1[0];
        w12 <= row_buf1[0];
        w20 <= row_buf2[1];
        w21 <= row_buf2[0];
        w22 <= row_buf2[0];
    end
end

always @(posedge pixel_clk) begin
    if(de_before_gauss) begin
        gauss_sum <= w00*1 + w01*2 + w02*1 + w10*2 + w11*4 + w12*2 + w20*1 + w21*2 + w22*1;
        gauss_8bit <= gauss_sum[11:4];
    end
end

always @(posedge pixel_clk) begin
    pdata_gauss <= {gauss_8bit[7:3], gauss_8bit[7:2], gauss_8bit[7:3]};
end

always @(posedge pixel_clk) begin
    de_gauss1 <= de_before_gauss;
    de_gauss2 <= de_gauss1;
end

// ---------------------- 阈值调整（保持不变） ----------------------
always @(posedge pixel_clk or negedge rst_n) begin
    if (!rst_n)
        binary_threshold <= 8'd128;
    else if (key_thresh_up)
        binary_threshold <= (binary_threshold >= 8'd255 - THRESH_STEP) ? 8'd255 : binary_threshold + THRESH_STEP;
    else if (key_thresh_down)
        binary_threshold <= (binary_threshold <= THRESH_STEP) ? 8'd0 : binary_threshold - THRESH_STEP;
end

always @(posedge pixel_clk or negedge rst_n) begin
    if (!rst_n)
        sobel_threshold <= 8'd64;
    else if (key_sobel_thresh_up)
        sobel_threshold <= (sobel_threshold >= 8'd255 - THRESH_STEP) ? 8'd255 : sobel_threshold + THRESH_STEP;
    else if (key_sobel_thresh_down)
        sobel_threshold <= (sobel_threshold <= THRESH_STEP) ? 8'd0 : sobel_threshold - THRESH_STEP;
end

// ---------------------- 二值化处理（保持不变） ----------------------
always @(posedge pixel_clk) begin
    binary_en_sync1 <= binary_en;
    binary_en_sync2 <= binary_en_sync1;
end

always @(posedge pixel_clk) begin
    data_before_binary <= gauss_en_sync2 ? pdata_gauss : data_before_gauss;
    de_before_binary   <= gauss_en_sync2 ? de_gauss2 : de_before_gauss;
end

wire [7:0] binary_in_8bit = gauss_en_sync2 ? gauss_8bit : gray_8bit;
always @(posedge pixel_clk) begin
    if(de_before_binary) begin
        binary_8bit <= (binary_in_8bit >= binary_threshold) ? 8'd255 : 8'd0;
        pdata_binary <= {binary_8bit[7:3], binary_8bit[7:2], binary_8bit[7:3]};
    end
end

always @(posedge pixel_clk) begin
    de_binary1 <= de_before_binary;
end

// ---------------------- Sobel边缘检测（修正延迟匹配） ----------------------
always @(posedge pixel_clk) begin
    sobel_en_sync1 <= sobel_en;
    sobel_en_sync2 <= sobel_en_sync1;
    edge_overlay_en_sync1 <= edge_overlay_en;
    edge_overlay_en_sync2 <= edge_overlay_en_sync1;
end

always @(posedge pixel_clk) begin
    data_before_sobel <= binary_en_sync2 ? pdata_binary : (gauss_en_sync2 ? pdata_gauss : data_before_gauss);
    de_before_sobel   <= binary_en_sync2 ? de_binary1 : (gauss_en_sync2 ? de_gauss2 : de_before_gauss);
end

// 原始数据流水线（修正延迟深度，与坐标流水线匹配）
always @(posedge pixel_clk) begin
    if(!rst_n) begin
        for(i = 0; i < 8; i = i + 1) begin
            original_data_pipe[i] <= 16'b0;
            de_original_pipe[i] <= 1'b0;
        end
    end else begin
        original_data_pipe[0] <= pdata_out1;
        de_original_pipe[0] <= de_out1;
        // 8级延迟，确保与Sobel输出同步
        for(i = 1; i < 8; i = i + 1) begin
            original_data_pipe[i] <= original_data_pipe[i-1];
            de_original_pipe[i] <= de_original_pipe[i-1];
        end
    end
end

// Sobel行缓冲与计算（保持不变）
always @(posedge pixel_clk) begin
    if(de_before_sobel) begin
        sobel_row_buf0[1] <= sobel_row_buf0[0];
        sobel_row_buf0[0] <= binary_en_sync2 ? binary_8bit : (gauss_en_sync2 ? gauss_8bit : gray_8bit);
        sobel_row_buf1[1] <= sobel_row_buf1[0];
        sobel_row_buf1[0] <= sobel_row_buf0[1];
        sobel_row_buf2[1] <= sobel_row_buf2[0];
        sobel_row_buf2[0] <= sobel_row_buf1[1];
    end
end

always @(posedge pixel_clk) begin
    if(de_before_sobel) begin
        s00 <= sobel_row_buf0[1];
        s01 <= sobel_row_buf0[0];
        s02 <= sobel_row_buf0[0];
        s10 <= sobel_row_buf1[1];
        s11 <= sobel_row_buf1[0];
        s12 <= sobel_row_buf1[0];
        s20 <= sobel_row_buf2[1];
        s21 <= sobel_row_buf2[0];
        s22 <= sobel_row_buf2[0];
    end
end

always @(posedge pixel_clk) begin
    if(de_before_sobel) begin
        gx <= (s02 - s00) + ((s12 - s10) << 1) + (s22 - s20);
        gy <= (s20 - s00) + ((s21 - s01) << 1) + (s22 - s02);
        sobel_mag <= (gx[10] ? -gx : gx) + (gy[10] ? -gy : gy);
        sobel_8bit <= (sobel_mag > 255) ? 8'd255 : sobel_mag[7:0];
    end
end

assign edge_detected = (sobel_8bit > sobel_threshold);

always @(posedge pixel_clk) begin
    pdata_sobel_gray <= {sobel_8bit[7:3], sobel_8bit[7:2], sobel_8bit[7:3]};
end

// ---------------------- 核心修正：边缘叠加逻辑（确保坐标匹配） ----------------------
always @(posedge pixel_clk) begin
    if(!rst_n)
        pdata_sobel_red <= 16'b0;
    else if(de_original_pipe[7]) begin  // 使用8级延迟后的原始数据有效信号
        if(in_center_region) begin  // 中心640x320区域
            pdata_sobel_red <= edge_detected ? 16'hF800 : original_data_pipe[7];
        end else begin  // 非中心区域
            pdata_sobel_red <= original_data_pipe[7];
        end
    end else begin
        pdata_sobel_red <= 16'b0;
    end
end

always @(posedge pixel_clk) begin
    pdata_sobel_final <= edge_overlay_en_sync2 ? pdata_sobel_red : pdata_sobel_gray;
end

// 修正Sobel有效信号延迟（匹配8级数据延迟）
always @(posedge pixel_clk) begin
    de_sobel1 <= de_before_sobel;
    de_sobel2 <= de_sobel1;
    de_sobel3 <= de_sobel2;
    de_sobel4 <= de_sobel3;  // 增加到4级延迟，总延迟与数据路径匹配
end

// ---------------------- 帧结束检测（保持不变） ----------------------
always @(posedge pixel_clk or negedge rst_n) begin
    if (!rst_n)
        vs_i_d1 <= 1'b0;
    else
        vs_i_d1 <= vs_i;
end

assign frame_end_detect = vs_i & !vs_i_d1;

always @(posedge pixel_clk or negedge rst_n) begin
    if (!rst_n) begin
        edge_pixel_count <= 0;
        edge_count_reg <= 0;
        significant_edge_o <= 1'b0;
    end else begin
        if (vs_i)
            edge_pixel_count <= 0;
        else if (de_before_sobel && edge_detected)
            edge_pixel_count <= edge_pixel_count + 1;

        if (frame_end_detect) begin
            edge_count_reg <= edge_pixel_count;
            significant_edge_o <= (edge_pixel_count > EDGE_COUNT_THRESHOLD);
        end
    end
end

// ---------------------- 输出选择（修正延迟同步） ----------------------
always @(posedge pixel_clk) begin
    pdata_out2 <= sobel_en_sync2 ? pdata_sobel_final : 
                 (binary_en_sync2 ? pdata_binary : 
                 (gauss_en_sync2 ? pdata_gauss : data_before_gauss));
    pdata_out3 <= pdata_out2;
    pdata_o    <= pdata_out3;
end

always @(posedge pixel_clk) begin
    de_out2 <= sobel_en_sync2 ? de_sobel4 :  // 使用修正后的Sobel有效信号
              (binary_en_sync2 ? de_binary1 : 
              (gauss_en_sync2 ? de_gauss2 : de_before_gauss));
    de_out3 <= de_out2;
    de_o    <= de_out3;
end

// 调试信号输出
assign debug_h_count = h_count;
assign debug_v_count = v_count;
assign debug_in_center = in_center_region;

endmodule
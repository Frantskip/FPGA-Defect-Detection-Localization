// osd_data_interface.v
// 功能: 汇集 Z, X, Y 数据，转换 Z (Distance) 为 BCD 码，并同步所有 OSD 数据的有效信号。

`timescale 1ns / 1ps

module osd_data_interface #(
    // ---------------------- 参数定义 (应与顶层和 BCD 模块保持一致) ----------------------
    parameter DATA_W        = 16,    // 原始数据位宽 (例如 16 bit)
    parameter FRAC_W        = 8,     // 小数位宽 (例如 8 bit)
    parameter BCD_DIGITS    = 4      // BCD 码的位数 (例如 4 位，最大显示 9999)
) (
    input                   clk,            // 时钟信号 (例如 clk_25M 或 cfg_clk)
    input                   rst_n,          // 复位信号（低有效）

    // ------------------- 输入：来自 xy_offset_calculator -------------------
    // X/Y 偏移量的 BCD 码和符号位 (假设已在 xy_offset_calculator 内部转换完成)
    input  [BCD_DIGITS*4-1:0] x_offset_bcd_i,   // X偏移的 BCD 码（绝对值）
    input                     x_offset_sign_i,  // X偏移符号位 (1: 负)
    input  [BCD_DIGITS*4-1:0] y_offset_bcd_i,   // Y偏移的 BCD 码（绝对值）
    input                     y_offset_sign_i,  // Y偏移符号位 (1: 负)
    input                     xy_bcd_valid_i,   // X/Y BCD 转换完成信号

    // ------------------- 输入：来自 binocular_distance -------------------
    // Z 距离的原始定点数
    input  [DATA_W-1:0]       distance_i,       // 物距 (Z)，定点数 Q(DATA_W-FRAC_W).FRAC_W
    input                     distance_valid_i, // 距离数据有效信号 (例如从 binocular_distance 模块来)

    // ------------------- 输出：用于 OSD 叠加模块 (osd_generator) -------------------
    output reg [BCD_DIGITS*4-1:0] dist_bcd_o,       // Z 距离的 BCD 码（整数部分绝对值）
    output reg                   dist_sign_o,      // Z 距离符号位 (Z 距离通常为正，但保留接口)
    
    output reg [BCD_DIGITS*4-1:0] x_bcd_o,          // X 偏移的 BCD 码
    output reg                   x_sign_o,         // X 偏移符号位
    
    output reg [BCD_DIGITS*4-1:0] y_bcd_o,          // Y 偏移的 BCD 码
    output reg                   y_sign_o,         // Y 偏移符号位
    
    output reg                   osd_data_ready_o  // 最终 OSD 数据有效信号（所有数据已锁存）
);

// ---------------------- 内部信号 ----------------------
wire [DATA_W-1:0] distance_int_abs; // 距离的绝对值整数部分 (用于 BCD 转换)
wire dist_bcd_ready;

// ---------------------- 1. Z 距离值预处理 ----------------------
// 提取 Z 距离的整数部分 (忽略符号位，距离通常为正)
assign distance_int_abs = distance_i[DATA_W-1] ? 
                          (~distance_i + 1'b1) >> FRAC_W :  // 如果是负数，取绝对值并右移
                          distance_i >> FRAC_W;            // 如果是正数，直接右移

// Z 距离的符号位 (通常为 0)
assign dist_sign_o = distance_i[DATA_W-1];


// ---------------------- 2. 实例化 BCD 转换模块 (用于 distance) ----------------------
// **注意: 此处需要您自行实现 bin_to_bcd 模块**
bin_to_bcd #(
    .INPUT_WIDTH (DATA_W - FRAC_W),  // 输入是整数部分位宽
    .BCD_DIGITS  (BCD_DIGITS)
) u_dist_bcd (
    .clk        (clk),
    .rst_n      (rst_n),
    .start_i    (distance_valid_i),  // 当距离数据有效时，启动 BCD 转换
    .data_i     (distance_int_abs),  // 输入距离的绝对值（整数部分）
    .bcd_o      (dist_bcd_o),        // 输出 BCD 结果
    .ready_o    (dist_bcd_ready)     // BCD 转换完成标志
);


// ---------------------- 3. 数据锁存和有效信号同步 ----------------------
// 当所有 BCD 数据（X/Y 和 Distance）都准备好时，锁存 BCD 码和符号位
always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        x_bcd_o <= 0;
        x_sign_o <= 0;
        y_bcd_o <= 0;
        y_sign_o <= 0;
        osd_data_ready_o <= 1'b0;
    end else begin
        // 只有当 X/Y 的 BCD 结果和 Distance 的 BCD 结果都有效时，才锁存数据
        if (xy_bcd_valid_i & dist_bcd_ready) begin
            // 锁存 X/Y 的 BCD 码和符号
            x_bcd_o <= x_offset_bcd_i;
            x_sign_o <= x_offset_sign_i;
            y_bcd_o <= y_offset_bcd_i;
            y_sign_o <= y_offset_sign_i;
            
            osd_data_ready_o <= 1'b1; // 通知 OSD 模块数据已更新
        end else begin
            osd_data_ready_o <= 1'b0;
        end
    end
end

endmodule
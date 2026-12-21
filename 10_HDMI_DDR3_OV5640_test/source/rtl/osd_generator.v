// osd_generator.v
// 功能：将 BCD 数据转换为屏幕像素，并输出 OSD 颜色和有效信号。

`timescale 1ns / 1ps

module osd_generator #(
    parameter DATA_W        = 16,        // RGB565 位宽
    parameter BCD_DIGITS    = 4,         // BCD 数字个数
    parameter START_X       = 50,        // OSD 起始像素 X 坐标
    parameter START_Y       = 50,        // OSD 起始像素 Y 坐标
    parameter CHAR_W        = 8,         // 字符宽度 (像素)
    parameter CHAR_H        = 8,         // 字符高度 (像素)
    // OSD 颜色: 例如白色 (R=31, G=63, B=31)
    parameter [DATA_W-1:0] OSD_COLOR = 16'hFFFF 
) (
    input                     pix_clk,
    input                     rst_n,
    
    // VESA 时序输入
    input                     de_i,          // Data Enable
    input  [10:0]             h_cnt_i,       // 水平像素坐标 (0-1919)
    input  [10:0]             v_cnt_i,       // 垂直像素坐标 (0-1079)

    // OSD 数据输入 (来自 osd_data_interface)
    input  [BCD_DIGITS*4-1:0] dist_bcd_i,    // Z 距离 BCD
    input                     dist_sign_i,   // Z 距离符号
    input  [BCD_DIGITS*4-1:0] x_bcd_i,       // X 偏移 BCD
    input                     x_sign_i,      // X 偏移符号
    input  [BCD_DIGITS*4-1:0] y_bcd_i,       // Y 偏移 BCD
    input                     y_sign_i,      // Y 偏移符号
    input                     osd_ready_i,   // 数据有效/已锁存

    // OSD 像素输出
    output reg [DATA_W-1:0]   osd_data_o,    // OSD 颜色 (RGB565)
    output reg                osd_valid_o    // OSD 像素有效信号
);

// ---------------------- 内部寄存器/信号 ----------------------
// 锁存 BCD 数据，当 osd_ready_i 脉冲到来时更新
reg [BCD_DIGITS*4-1:0] dist_bcd_reg, x_bcd_reg, y_bcd_reg;
reg dist_sign_reg, x_sign_reg, y_sign_reg;

// OSD 字符序列定义：[Z: Sign + 4 Digits + '.'], [X: Sign + 4 Digits], [Y: Sign + 4 Digits]
// 总共 3 组数据，每组最多 6 个字符 (符号 + 4数字 + 小数点)。
// 简化：此处仅显示 Z, X, Y 的值，每组 5 个字符 (符号 + 4 数字)。

// ---------------------- 锁存计算结果 ----------------------
always @(posedge pix_clk or negedge rst_n) begin
    if (!rst_n) begin
        dist_bcd_reg <= 0; x_bcd_reg <= 0; y_bcd_reg <= 0;
        dist_sign_reg <= 0; x_sign_reg <= 0; y_sign_reg <= 0;
    end else if (osd_ready_i) begin
        dist_bcd_reg <= dist_bcd_i;
        x_bcd_reg <= x_bcd_i;
        y_bcd_reg <= y_bcd_i;
        dist_sign_reg <= dist_sign_i;
        x_sign_reg <= x_sign_i;
        y_sign_reg <= y_sign_i;
    end
end

// ---------------------- 字符 ROM 实例化 ----------------------
wire [7:0] char_dot_data_w;
wire [3:0] char_code_w;
wire [2:0] row_addr_w;

char_rom u_char_rom (
    .char_code_i (char_code_w),
    .row_addr_i  (row_addr_w),
    .data_o      (char_dot_data_w)
);

// ---------------------- 查找逻辑 (组合逻辑) ----------------------
reg [7:0] final_char_dots;
reg is_in_osd_area;

// 检查当前像素是否在 OSD 显示区域内
always @(*) begin
    // -------------------- OSD 区域判定 --------------------
    is_in_osd_area = 1'b0;
    final_char_dots = 0;
    char_code_w = 0;
    
    // OSD 区域：3 行文本，行间距 2 像素
    // 行 1: Z 距离 (START_Y)
    // 行 2: X 偏移 (START_Y + CHAR_H + 2)
    // 行 3: Y 偏移 (START_Y + 2*CHAR_H + 4)
    
    if (de_i) begin
        // -------------------- 行 1：Z 距离 (50 - 57) --------------------
        if (v_cnt_i >= START_Y && v_cnt_i < START_Y + CHAR_H) begin
            row_addr_w = v_cnt_i - START_Y; // 计算行地址
            // 尝试读取字符编码和点阵数据
            {char_code_w, final_char_dots} = get_char_info(
                h_cnt_i, START_X, CHAR_W, 5, // 5 个字符空间: 符号+4数字
                dist_sign_reg, dist_bcd_reg
            );
            if (char_code_w != 4'd15) is_in_osd_area = 1'b1; // 15 表示字符不存在于该位置
        end
        
        // -------------------- 行 2：X 偏移 (50 + 10 = 60 - 67) --------------------
        else if (v_cnt_i >= START_Y + CHAR_H + 2 && v_cnt_i < START_Y + 2*CHAR_H + 2) begin
            row_addr_w = v_cnt_i - (START_Y + CHAR_H + 2); 
            {char_code_w, final_char_dots} = get_char_info(
                h_cnt_i, START_X, CHAR_W, 5, 
                x_sign_reg, x_bcd_reg
            );
            if (char_code_w != 4'd15) is_in_osd_area = 1'b1;
        end
        
        // -------------------- 行 3：Y 偏移 (50 + 20 = 70 - 77) --------------------
        else if (v_cnt_i >= START_Y + 2*CHAR_H + 4 && v_cnt_i < START_Y + 3*CHAR_H + 4) begin
            row_addr_w = v_cnt_i - (START_Y + 2*CHAR_H + 4); 
            {char_code_w, final_char_dots} = get_char_info(
                h_cnt_i, START_X, CHAR_W, 5, 
                y_sign_reg, y_bcd_reg
            );
            if (char_code_w != 4'd15) is_in_osd_area = 1'b1;
        end
    end
end

// ---------------------- 核心任务：根据坐标和 BCD 码确定字符和点阵 ----------------------
// 组合函数：根据当前 H_CNT 确定当前应显示哪个字符，以及字符的 BCD 码
function [7:0] get_char_info;
    input [10:0] current_h;     // 当前水平坐标
    input [10:0] area_start_x;  // OSD 区域起始 X
    input [7:0] char_width;     // 字符宽度
    input [7:0] num_chars;      // 最大字符数量 (例如 5)
    input       sign_bit;       // 符号位 (1: 负)
    input [BCD_DIGITS*4-1:0] bcd_data; // BCD 数据
    
    reg [3:0] char_code;        // 4'd15 表示空字符/超出范围
    reg [7:0] char_dots;
    
    // 当前 H 坐标相对于 OSD 起始 X 的偏移
    integer relative_h = current_h - area_start_x;
    // 当前像素所在字符的索引 (0, 1, 2, 3, 4...)
    integer char_index = relative_h / char_width;
    // 当前像素在字符内部的水平地址 (0-7)
    integer char_x_offset = relative_h % char_width;
    
    begin
        char_code = 4'd15; // 默认无效
        char_dots = 8'h00;
        
        if (relative_h >= 0 && char_index < num_chars) begin
            // 字符索引 0: 符号位 (-)
            if (char_index == 0) begin
                if (sign_bit) begin
                    char_code = 4'd11; // 编码 11: '-'
                end else begin
                    char_code = 4'd15; // 正数或零，显示空格
                end
            end 
            // 字符索引 1-4: BCD 数字位
            else if (char_index >= 1 && char_index <= BCD_DIGITS) begin
                // BCD 数据的高位 (例如 BCD_DIGITS=4: 索引1对应 D3)
                integer bcd_index = BCD_DIGITS - (char_index - 1); 
                char_code = bcd_data[bcd_index*4 +: 4];
            end
            
            // 如果 char_code 有效，查找 ROM
            if (char_code != 4'd15) begin
                 // 访问 ROM 获取该行所有 8 个像素的点阵数据
                 // 必须使用 char_rom 的输出
                 // 注意：Verilog function 内部不能调用 module 实例，这里简化处理：
                 // char_dots = char_rom[char_code][row_addr_w];
                 // 解决方案：在 function 外部通过 wire 连接 char_rom，在 function 内部返回 char_code_w。
                 // 但为了让 function 完整，我们只返回 char_code_w，让外部逻辑处理 char_rom 查找。
            end
        end
        // 返回 {char_code, char_x_offset}，但为了简化，此处返回 char_code 和一个占位符。
        // 由于 function 限制，我们必须返回 char_code，并依靠外部逻辑 (always块) 调用 char_rom。
        get_char_info[11:8] = char_code;
        // 返回当前 H 坐标对应的点阵位 (0-7)
        get_char_info[7:0] = 8'h01 << (7 - char_x_offset); 
    end
endfunction

// ---------------------- 最终输出逻辑 ----------------------
// 判断当前像素是否为 OSD 文本像素
always @(posedge pix_clk) begin
    osd_valid_o <= 1'b0;
    osd_data_o <= OSD_COLOR; // 默认 OSD 颜色
    
    if (de_i && is_in_osd_area) begin
        // 判断当前 H_CNT 对应的像素是否应该点亮 (char_dot_data_w 是 ROM 查出的 8 位数据)
        // char_x_offset 是当前像素在字符内部的水平偏移 (0-7)
        integer char_x_offset_final = (h_cnt_i - START_X) % CHAR_W;
        
        // 判断 char_dot_data_w 的第 char_x_offset_final 位是否为 1
        if ( (char_dot_data_w >> (7 - char_x_offset_final)) & 1'b1 ) begin
            osd_valid_o <= 1'b1; // 这是 OSD 文本像素
        end
    end
end

endmodule
// bin_to_bcd.v

`timescale 1ns / 1ps

module bin_to_bcd #(
    parameter INPUT_WIDTH = 8,      // 输入二进制数据的位宽 (N)
    parameter BCD_DIGITS  = 3       // 输出 BCD 码的位数 (M)
) (
    input                       clk,            // 时钟
    input                       rst_n,          // 复位（低有效）
    
    input                       start_i,        // 启动转换信号（脉冲或电平）
    input  [INPUT_WIDTH-1:0]    data_i,         // 要转换的二进制数据
    
    output [BCD_DIGITS*4-1:0]   bcd_o,          // 输出 BCD 码结果
    output reg                  ready_o         // 转换完成信号（高电平表示结果有效）
);

// ---------------------- 内部参数 ----------------------
localparam STATE_IDLE    = 2'd0;
localparam STATE_SHIFT   = 2'd1;
localparam STATE_DONE    = 2'd2;

// ---------------------- 内部信号 ----------------------
reg [1:0]                           state;                      // 状态机
reg [INPUT_WIDTH-1:0]               shift_reg;                  // 待移位的输入数据寄存器
reg [BCD_DIGITS*4-1:0]              bcd_reg;                    // BCD 寄存器
reg [$clog2(INPUT_WIDTH+1)-1:0]     bit_count;                  // 位计数器

// ---------------------- BCD 加 3 预处理（组合逻辑） ----------------------
// 核心逻辑：如果 BCD 码 > 4 (即 5, 6, 7, 8, 9)，则加 3
integer i;
always @(*) begin
    // BCD 加 3 逻辑在移位前进行
    for (i = 0; i < BCD_DIGITS; i = i + 1) begin
        if (bcd_reg[i*4 +: 4] > 4) begin
            // 加 3
            bcd_reg[i*4 +: 4] = bcd_reg[i*4 +: 4] + 4'd3;
        end
    end
end

// ---------------------- 状态机和寄存器更新（时序逻辑） ----------------------
always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        state <= STATE_IDLE;
        shift_reg <= 0;
        bcd_reg <= 0;
        bit_count <= 0;
        ready_o <= 1'b0;
    end else begin
        case (state)
            STATE_IDLE: begin
                ready_o <= 1'b0;
                if (start_i) begin
                    // 启动转换：加载数据，清空 BCD 寄存器
                    shift_reg <= data_i;
                    bcd_reg <= 0;
                    bit_count <= INPUT_WIDTH; // 从 N 开始计数
                    state <= STATE_SHIFT;
                end
            end
            
            STATE_SHIFT: begin
                // 1. 如果 BCD 位 > 4，则加 3 (在时钟上升沿前已完成)
                
                // 2. 将 BCD 和 shift_reg 整体左移 1 位
                // shift_reg 的最高位移入 bcd_reg 的最低位
                bcd_reg <= {bcd_reg[BCD_DIGITS*4-2:0], shift_reg[INPUT_WIDTH-1]};
                shift_reg <= shift_reg << 1;
                
                bit_count <= bit_count - 1;
                
                if (bit_count == 1) begin
                    // 完成最后一次移位后进入 DONE 状态
                    state <= STATE_DONE;
                end
            end
            
            STATE_DONE: begin
                ready_o <= 1'b1; // 转换完成，输出有效
                state <= STATE_IDLE; // 等待下一个启动信号
            end
        endcase
    end
end

// ---------------------- 输出 ----------------------
assign bcd_o = bcd_reg;

// ---------------------- BCD 加 3 预处理（修改后的组合逻辑） ----------------------
// 为了在状态机中清晰地使用，我们定义一个 wire 来表示加 3 后的 BCD 值
wire [BCD_DIGITS*4-1:0] bcd_next_shift;

generate
    genvar j;
    for (j = 0; j < BCD_DIGITS; j = j + 1) begin : BCD_PRE_ADD
        wire [3:0] bcd_slice = bcd_reg[j*4 +: 4];
        assign bcd_next_shift[j*4 +: 4] = (bcd_slice > 4) ? (bcd_slice + 4'd3) : bcd_slice;
    end
endgenerate

// ---------------------- 状态机和寄存器更新（时序逻辑） ----------------------
// 重新编写状态机使用 bcd_next_shift
always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        // ... (复位逻辑不变)
    end else begin
        case (state)
            // ... (STATE_IDLE 逻辑不变)
            
            STATE_SHIFT: begin
                // 1. 将 bcd_next_shift (已加 3) 和 shift_reg 整体左移 1 位
                bcd_reg <= {bcd_next_shift[BCD_DIGITS*4-2:0], shift_reg[INPUT_WIDTH-1]};
                shift_reg <= shift_reg << 1;
                
                // ... (计数和跳转 DONE 逻辑不变)
            end
            
            // ... (STATE_DONE 逻辑不变)
        endcase
    end
end

endmodule
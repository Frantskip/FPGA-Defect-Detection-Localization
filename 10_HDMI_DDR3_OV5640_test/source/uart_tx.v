`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////////
// Module Name: uart_tx
// Description: 通用 UART 发送模块 (8N1: 8位数据，无校验，1位停止位)
//              该模块是基于您之前提供的 uart_top 结构推导的简化版本。
//////////////////////////////////////////////////////////////////////////////////

`define UD #1

module uart_tx #(
    parameter BPS_NUM = 16'd217 // 波特率时钟周期数 (25MHz / 115200 bps ≈ 217)
)(
    input              clk,        // 系统时钟 (e.g., 25MHz)
    input              rst_n,      // 复位信号，低电平有效
    input      [7:0]   tx_data,    // 待发送的 8 位数据
    input              tx_pluse,   // 发送启动脉冲 (一个时钟周期)
    output reg         uart_tx,    // 串口发送数据线
    output             tx_busy     // 正在发送数据的标志
);

// --- 内部信号定义 ---
reg [15:0] baud_cnt;   // 波特率计数器
reg [3:0]  bit_cnt;    // 位计数器 (0-9: 启动位, 8位数据, 停止位)
reg [9:0]  shift_reg;  // 10位移位寄存器 (启动位 + 8位数据 + 停止位)
reg        tx_busy_r;  // tx_busy 信号的内部寄存器

// --- tx_busy 逻辑 ---
assign tx_busy = tx_busy_r;

// --- 波特率时钟生成 ---
// 在每个波特率周期内产生一个 tx_tick 脉冲
wire tx_tick;
assign tx_tick = (baud_cnt == BPS_NUM - 1'b1);

always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        baud_cnt <= 16'd0;
    end else if (tx_busy_r) begin
        if (tx_tick)
            baud_cnt <= 16'd0;
        else
            baud_cnt <= baud_cnt + 1'b1;
    end else begin
        baud_cnt <= 16'd0;
    end
end

// --- 状态控制及移位寄存器逻辑 ---
always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        tx_busy_r <= 1'b0;
        bit_cnt   <= 4'd0;
        shift_reg <= 10'h3ff; // 默认空闲高电平
        uart_tx   <= 1'b1;     // 默认空闲高电平
    end else begin
        // 1. 启动发送
        if (tx_pluse && !tx_busy_r) begin
            tx_busy_r <= 1'b1;
            bit_cnt   <= 4'd0; // 从 0 开始计数 (启动位)
            // 组装移位寄存器: [0]:启动位(0), [1-8]:数据, [9]:停止位(1)
            shift_reg <= {1'b1, tx_data, 1'b0}; 
        end
        // 2. 正在发送
        else if (tx_busy_r) begin
            if (tx_tick) begin
                // 每波特率周期移位并输出
                uart_tx <= shift_reg[0]; // 最低位是当前发送的位
                shift_reg <= shift_reg >> 1;
                
                if (bit_cnt == 4'd9) begin // 10位 (0到9) 全部发送完毕
                    tx_busy_r <= 1'b0;
                    bit_cnt   <= 4'd0;
                    uart_tx   <= 1'b1; // 恢复空闲状态
                end else begin
                    bit_cnt <= bit_cnt + 1'b1;
                end
            end
        end
        // 3. 空闲状态
        else begin
            uart_tx <= 1'b1;
            // 其他信号保持不变
        end
    end
end

endmodule
`timescale 1ns / 1ps

module key_debounce (
    input          clk,       // 时钟信号 (例如 25MHz)
    input          rst_n,     // 复位信号 (低有效)
    input          key_in,    // 原始按键输入 (假设低电平有效)
    
    output         key_out,   // 消抖后的稳定按键电平 (低电平有效)
    output reg     key_pulse  // **修正：声明为 output reg**
);

// ------------------- 参数定义 -------------------
// 25MHz 时钟周期是 40ns。计数到 10ms (消抖时间)
parameter DEBOUNCE_CNT_MAX = 18'd250000; 
localparam CNT_WIDTH = 18; 

// ------------------- 内部寄存器 -------------------
reg [CNT_WIDTH-1:0] cnt;        // 消抖计数器
reg                 key_reg;      // 原始按键信号打一拍 
reg                 key_stable;   // 消抖后的稳定按键电平
reg                 key_prev;     // 用于脉冲检测的上一周期稳定电平

// ------------------- 信号输出 -------------------
// key_out 保持为 wire，通过 assign 连接内部 reg key_stable
assign key_out = key_stable;

// ------------------- 核心消抖逻辑 -------------------
always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        key_reg    <= 1'b1; 
        cnt        <= 18'd0;
        key_stable <= 1'b1;
    end else begin
        // 1. 同步原始输入
        key_reg <= key_in;
        
        // 2. 判断是否开始计数或复位计数
        if (key_reg != key_stable) begin
            // 原始输入与稳定状态不一致，开始/继续计数
            if (cnt == DEBOUNCE_CNT_MAX) begin
                // 计数达到最大值，电平稳定
                key_stable <= key_reg;
                cnt        <= 18'd0;
            end else begin
                // 继续计数
                cnt <= cnt + 1'b1;
            end
        end else begin
            // 稳定状态：停止计数
            cnt <= 18'd0;
        end
    end
end

// ------------------- 脉冲生成逻辑 -------------------
// 产生一个单周期脉冲：当稳定电平从 '1' (未按下) 变为 '0' (按下) 时
always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        key_prev  <= 1'b1;
        key_pulse <= 1'b0; // key_pulse 现已声明为 reg，赋值合法
    end else begin
        key_prev <= key_stable; 
        
        // 脉冲检测
        key_pulse <= key_prev & (~key_stable); // key_pulse 现已声明为 reg，赋值合法
    end
end

endmodule
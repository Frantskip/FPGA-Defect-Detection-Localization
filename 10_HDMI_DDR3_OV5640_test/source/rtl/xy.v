module xy_offset_calculator #(
    // ---------------------- 摄像头内参（需根据标定结果修改）----------------------
    parameter integer U0        = 960,   // 图像中心u坐标（主点u，像素），标定时获取
    parameter integer V0        = 540,   // 图像中心v坐标（主点v，像素），标定时获取
    parameter integer FX        = 1749,   // x方向焦距（像素），标定时获取（fx = f / dx，dx为像素物理尺寸）
    parameter integer FY        = 1749,   // y方向焦距（像素），标定时获取（fy = f / dy，dy为像素物理尺寸）
    // ---------------------------------------------------------------------------
    parameter integer DATA_W    = 16,    // 数据位宽（整数+小数）
    parameter integer FRAC_W    = 8      // 小数位宽（定点数格式：Q(DATA_W-FRAC_W).FRAC_W）
) (
    input                   clk,        // 时钟信号
    input                   rst_n,      // 复位信号（低有效）
    input  [DATA_W-1:0]     u_obj,      // 物品中心u坐标（图像像素，定点数）
    input  [DATA_W-1:0]     v_obj,      // 物品中心v坐标（图像像素，定点数）
    input  [DATA_W-1:0]     z_dist,     // 物距（物品到摄像头的垂直距离，mm，定点数）
    output [DATA_W-1:0]     x_offset,   // x方向实际偏移量（mm，定点数）
    output [DATA_W-1:0]     y_offset,   // y方向实际偏移量（mm，定点数）
    output                  valid       // 输出有效信号（x/y偏移均有效）
);

// ---------------------- 步骤1：计算图像像素偏移量（Δu, Δv）----------------------
// 注：U0/V0为整数，需转换为定点数格式（扩展小数位，与输入坐标格式对齐）
reg [DATA_W-1:0] delta_u, delta_v;
reg step1_valid;

always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        delta_u <= 0;
        delta_v <= 0;
        step1_valid <= 1'b0;
    end else begin
        // 像素偏移 = 物品坐标 - 图像中心坐标（均为定点数）
        delta_u <= u_obj - ({U0, {FRAC_W{1'b0}}});  // Δu = u_obj - U0（扩展U0为定点数）
        delta_v <= v_obj - ({V0, {FRAC_W{1'b0}}});  // Δv = v_obj - V0
        step1_valid <= 1'b1;  // 像素偏移计算完成
    end
end

// ---------------------- 步骤2：像素偏移→实际物理偏移（ΔX, ΔY）----------------------
// 核心公式：
// ΔX = (Δu × Z) / FX  （x方向实际偏移，mm）
// ΔY = (Δv × Z) / FY  （y方向实际偏移，mm）
// 注：定点数运算需保持位宽对齐，除法通过“乘以倒数”实现（提前计算FX/FY的倒数）

// 预计算FX和FY的倒数（定点数格式，Q(DATA_W-FRAC_W).FRAC_W）
// 例如：FX=640 → 1/FX≈0.0015625，用8位小数表示为0.0015625×2^8=0.4096→近似为1（需根据实际精度调整）
parameter [DATA_W-1:0] FX_INV = (1 << FRAC_W) / FX;  // 1/FX的定点数表示
parameter [DATA_W-1:0] FY_INV = (1 << FRAC_W) / FY;  // 1/FY的定点数表示

reg [DATA_W-1:0] x_offset_reg, y_offset_reg;
reg step2_valid;

always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        x_offset_reg <= 0;
        y_offset_reg <= 0;
        step2_valid <= 1'b0;
    end else if (step1_valid) begin
        // ΔX计算：(Δu × Z) × (1/FX)，乘法后右移FRAC_W位保持定点格式
        x_offset_reg <= ( (delta_u * z_dist) >> FRAC_W ) * FX_INV;
        // ΔY计算：(Δv × Z) × (1/FY)
        y_offset_reg <= ( (delta_v * z_dist) >> FRAC_W ) * FY_INV;
        step2_valid <= 1'b1;  // 物理偏移计算完成
    end else begin
        step2_valid <= 1'b0;
    end
end

// 输出赋值
assign x_offset = x_offset_reg;
assign y_offset = y_offset_reg;
assign valid = step2_valid;

endmodule
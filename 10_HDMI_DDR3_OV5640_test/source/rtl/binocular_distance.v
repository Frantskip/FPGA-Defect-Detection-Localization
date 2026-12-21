module binocular_distance (
    input               clk,            // 时钟信号（如50MHz）
    input               rst_n,          // 复位信号（低电平有效）
    input       [15:0]  x_left,         // 左图缺陷x坐标（像素，16位）
    input       [15:0]  x_right,        // 右图缺陷x坐标（像素，16位）
    input               coord_valid,    // 坐标有效信号（高电平表示x_left/x_right有效）
    output reg  [31:0]  distance,       // 计算出的距离（单位：毫米，32位）
    output reg          distance_valid  // 距离有效信号（高电平表示结果有效）
);

// -------------------------- 可配置参数（根据实际标定和硬件修改） --------------------------
parameter   FX_PIXEL    = 16'd1749;     // 左相机x轴焦距（像素），例如：800像素
parameter   B_MM        = 16'd30;     // 基线长度（毫米），例如：100mm（10厘米）
parameter   DISP_MIN    = 16'd1;       // 最小有效视差（避免除以0或过小值）
parameter   DISP_MAX    = 16'd255;     // 最大有效视差（超过此值视为无效）
// ----------------------------------------------------------------------------------------

// 内部信号
reg  [15:0] disparity;                 // 视差（x_left - x_right）
reg         disparity_valid;            // 视差有效标志
reg  [31:0] fx_b_product;              // fx * B的乘积（中间结果）


// 步骤1：计算视差（disparity = x_left - x_right）
always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        disparity <= 16'd0;
        disparity_valid <= 1'b0;
    end else if (coord_valid) begin
        // 视差必须为正数（左图x坐标应大于右图，否则无效）
        if (x_left > x_right) begin
            disparity <= x_left - x_right;
            // 视差需在有效范围内
            disparity_valid <= ( (x_left - x_right) >= DISP_MIN && (x_left - x_right) <= DISP_MAX ) ? 1'b1 : 1'b0;
        end else begin
            disparity <= 16'd0;
            disparity_valid <= 1'b0;
        end
    end else begin
        disparity_valid <= 1'b0;
    end
end


// 步骤2：计算 fx * B（提前计算乘积，减少除法延迟）
always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        fx_b_product <= 32'd0;
    end else begin
        fx_b_product <= FX_PIXEL * B_MM;  // 16位 * 16位 = 32位
    end
end


// 步骤3：计算距离（distance = (fx * B) / disparity）
// 注意：FPGA中除法需用专用IP或移位实现，此处简化为组合逻辑（实际需根据FPGA型号优化）
always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        distance <= 32'd0;
        distance_valid <= 1'b0;
    end else if (disparity_valid) begin
        // 除法：32位被除数 / 16位除数 = 32位商（距离）
        distance <= fx_b_product / disparity;
        distance_valid <= 1'b1;  // 距离计算完成，输出有效
    end else begin
        distance <= 32'd0;
        distance_valid <= 1'b0;
    end
end


endmodule
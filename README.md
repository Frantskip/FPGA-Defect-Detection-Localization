# 智检定位系统 · FPGA 缺陷检测与定位

> 2025 年 FPGA 竞赛作品匿名公开存档 · Pango Logos `PGL50H` · OV5640 · DDR3 · HDMI

本仓库整理自一份竞赛作品工程，目标是基于 FPGA 完成“图像采集—实时图像处理—缺陷区域可视化—空间定位”的一体化设计。工程以 Pango（紫光同创）`PGL50H-6-FBG484` 为目标器件，默认输入分辨率为 **1280×720**，视频通路采用 OV5640 摄像头、DDR3 帧缓存与 HDMI 输出，并在像素流水线中实现灰度化、高斯平滑、二值化、Sobel 边缘计算及红色边缘叠加。

> [!IMPORTANT]
> 这是竞赛作品的**原始工程快照与匿名公开资料**，不是经过重新验收的量产版本。作品报告保留了原稿的设计叙述与指标；RTL 实际实现范围、未接通的数据链路、原始构建时序问题等，请先阅读[实现边界与已知限制](#实现边界与已知限制)。本仓库未重新运行 PDS 综合，也未上板复测。

## 目录

- [项目概览](#项目概览)
- [系统组成](#系统组成)
- [图像处理流水线](#图像处理流水线)
- [视频缓存、显示与人机交互](#视频缓存显示与人机交互)
- [仓库结构](#仓库结构)
- [工具链与打开方式](#工具链与打开方式)
- [构建记录与当前验证状态](#构建记录与当前验证状态)
- [实现边界与已知限制](#实现边界与已知限制)
- [匿名化与隐私清理](#匿名化与隐私清理)
- [作品报告预览](#作品报告预览)
- [第三方代码与许可](#第三方代码与许可)

## 项目概览

作品名称为 **“智检定位系统”**。按照原报告的设计目标，系统面向金属表面、PCB 焊点等场景的缺陷检测与空间定位，将摄像头采集、图像预处理、边缘提取、区域标记与测距定位集成在同一套硬件系统中。

在当前源码中可以直接找到的工程能力包括：

- **摄像头接入**：上电延时、OV5640 寄存器配置、8 位像素拼接为 16 位 RGB565，以及像素时钟分频。
- **流水线图像处理**：灰度化、3×3 高斯加权、可调阈值二值化、Sobel 梯度近似、灰度边缘显示与红色边缘叠加。
- **帧缓存与显示**：1280×720 像素流的 DDR3 帧缓存读写、AXI 控制器连接、DDR3 软核，以及 HDMI 收发桥接芯片的 I²C 配置和显示时序生成。
- **按键交互**：四路按键消抖；模式键循环切换六种显示模式，增减键调节二值化阈值，另一按键切换状态 LED。
- **定位算法雏形**：保留了视差测距 `binocular_distance`、像素偏移到物理偏移换算 `xy_offset_calculator`，以及 8N1 UART 发送模块。但这条链路在当前顶层中**没有被完整接通**，不能视为已经实现的定位功能。

## 系统组成

```mermaid
flowchart LR
    CAM["OV5640 摄像头<br/>顶层默认选择 CMOS1"] --> PIPE["cmos_8_16bit<br/>8→16 位拼接 + 像素处理流水线"]
    PIPE --> FB["fram_buf<br/>wr_buf / rd_buf / wr_rd_ctrl_top"]
    FB <-->|"AXI / 32 位 DDR3 数据"| DDR["DDR3_50H 软核"]
    FB --> SYNC["sync_vg + RGB565→RGB888 映射"]
    SYNC --> HDMI["ms72xx_ctl<br/>MS7200 / MS7210 配置 + HDMI 输出"]
    KEY["4 路按键 + key_debounce"] --> PIPE
    PIPE -.-> LED["LED / 心跳"]
    PIPE -.->|"h_pos / v_pos 尚未驱动"| LOC["binocular_distance → xy_offset_calculator"]
    LOC -.-> UART["uart_tx · 25 MHz / 115200 bit/s"]
```

顶层模块为 [`hdmi_ddr_ov5640_top`](10_HDMI_DDR3_OV5640_test/source/rtl/hdmi_ddr_ov5640_top.v)，输入为 50 MHz 系统时钟；`pll` IP 产生视频、配置与 25 MHz 逻辑时钟。图中定位与 UART 的虚线链路仅表示 RTL 中预留的调用关系，不代表已经输出真实缺陷坐标。

## 图像处理流水线

图像变换集中在 [`cmos_8_16bit.v`](10_HDMI_DDR3_OV5640_test/source/rtl/cmos_8_16bit.v)。该模块先在场同步上升沿使能，把摄像头连续两个 8 位字节拼接成 RGB565，再通过使能信号选择处理阶段，并在 `pixel_clk` 域完成数据与有效信号的流水线对齐。

顶层状态机 `current_mode` 提供以下六种模式（默认从模式 0 开始，每次模式按键切换一档）：

| `current_mode` | 模式名 | 顶层开启的处理 | 实际效果（按 RTL） |
| --- | --- | --- | --- |
| 0 | `MODE_RGB_ORIGINAL` | 无 | 原始 RGB565 图像直通 |
| 1 | `MODE_GRAYSCALE` | `gray_en` | 对 RGB888 扩展值计算 `Y=(77R+150G+29B)>>8`，重组为灰度 RGB565 |
| 2 | `MODE_GAUSS_FILTER` | 灰度 + 高斯 | 使用 `1-2-1 / 2-4-2 / 1-2-1` 权重和移位实现 3×3 平滑的流水线版本 |
| 3 | `MODE_BINARY` | 灰度 + 高斯 + 二值化 | 与阈值比较，输出黑/白两级像素；默认阈值 128，按键每次调节 4 |
| 4 | `MODE_SOBEL_GRAY` | 灰度 + 高斯 + 二值化 + Sobel | 计算 `Gx/Gy`，用 `abs(Gx)+abs(Gy)` 近似幅值并输出边缘灰度图；默认阈值 64 |
| 5 | `MODE_SOBEL_RED_OVER` | 以上全部 + 边缘叠加 | 在画面中心 640×360 区域内，把超过 Sobel 阈值的像素替换为 RGB565 红色 `16'hF800`，区域外显示延迟对齐后的原图 |

几点实现说明：

- Sobel 的梯度计算使用加减与左移，幅值采用绝对值之和，避免平方和开方；`Gx/Gy` 由三行寄存器窗口上的差分权重得到。
- 模式 4/5 的名字沿用源码注释。按当前使能逻辑，这两个模式也开启了 `binary_en`，因此 Sobel 行缓存接收的是二值化后的数据，而不是独立的 8 位连续灰度梯度；这一点与报告文字中的“灰度边缘”描述并不完全一致。
- 高斯阶段在源码中采用每行两个历史像素寄存器组成简化的寄存器窗口，并非完整的双行 RAM 行缓存结构；不要把它直接等同于成熟的 3×3 卷积 IP。
- 模式 5 在 RTL 中叠加的是**红色**；原报告的抽象描述和实验照片中存在“蓝色边缘”的表述，属于原稿与代码版本差异，公开版报告未改写这些技术表述。
- 只有默认选中的 `cmos1_8_16bit` 实例接收了 `gray_en`、`gauss_en`、`binary_en`、`sobel_en`、`edge_overlay_en` 和阈值按键；`cmos2_8_16bit` 实例未连接这些处理使能。

## 视频缓存、显示与人机交互

### 1. 摄像头与时钟

- [`power_on_delay.v`](10_HDMI_DDR3_OV5640_test/source/rtl/power_on_delay.v) 与 [`reg_config.v`](10_HDMI_DDR3_OV5640_test/source/rtl/reg_config.v) 负责 OV5640 上电时序和寄存器配置；接口为 I²C。
- [`cmos_8_16bit.v`](10_HDMI_DDR3_OV5640_test/source/rtl/cmos_8_16bit.v) 将 8 位接口拼成 RGB565，并生成半速像素时钟与像素处理流水线。
- [`pll/`](10_HDMI_DDR3_OV5640_test/source/rtl/pll) 为 Pango PLL IP；顶层注释标注 `pix_clk` 约 37.125 MHz（720P30）、`cfg_clk` 10 MHz、`clk_25M` 25 MHz，输入系统时钟 50 MHz。
- 顶层通过宏 `` `define CMOS_1 `` 选择摄像头 1；源码保留了 CMOS2 的引脚和实例，可手动切换宏，但默认模式下 CMOS2 的图像处理使能未接入。

### 2. DDR3 帧缓存与 HDMI

- [`fram_buf.v`](10_HDMI_DDR3_OV5640_test/source/rtl/fram_buf.v) 是帧缓存顶层，内部组合 [`wr_buf.v`](10_HDMI_DDR3_OV5640_test/source/rtl/wr_buf.v)、[`rd_buf.v`](10_HDMI_DDR3_OV5640_test/source/rtl/rd_buf.v)、[`wr_cmd_trans.v`](10_HDMI_DDR3_OV5640_test/source/rtl/wr_cmd_trans.v)、[`wr_ctrl.v`](10_HDMI_DDR3_OV5640_test/source/rtl/wr_ctrl.v)、[`rd_ctrl.v`](10_HDMI_DDR3_OV5640_test/source/rtl/rd_ctrl.v) 与 [`wr_rd_ctrl_top.v`](10_HDMI_DDR3_OV5640_test/source/rtl/wr_rd_ctrl_top.v)。默认参数为 `H_NUM=1280`、`V_NUM=720`、`PIX_WIDTH=16`、`MEM_DQ_WIDTH=32`，通过 AXI 接口访问 DDR3。
- [`DDR3_50H/`](10_HDMI_DDR3_OV5640_test/source/rtl/DDR3_50H) 是随工程保存的 Pango DDR3 软核及其 PHY、控制、示例与仿真源码。
- [`sync_vg.v`](10_HDMI_DDR3_OV5640_test/source/rtl/sync_vg.v) 产生显示同步与有效信号；[`ms72xx_ctl.v`](10_HDMI_DDR3_OV5640_test/source/rtl/ms72xx_ctl.v)、[`ms7200_ctl.v`](10_HDMI_DDR3_OV5640_test/source/rtl/ms7200_ctl.v)、[`ms7210_ctl.v`](10_HDMI_DDR3_OV5640_test/source/rtl/ms7210_ctl.v)、[`iic_dri.v`](10_HDMI_DDR3_OV5640_test/source/rtl/iic_dri.v) 负责 HDMI 桥接芯片配置。最终把 16 位 RGB565 扩展补零成 24 位 RGB 分量输出。
- 顶层还保留了 `wr_fram_buf`、`rd_fram_buf` 两个帧缓存 FIFO IP，用于跨时钟域的数据缓冲。

### 3. 按键、LED 与串口

- [`key_debounce.v`](10_HDMI_DDR3_OV5640_test/source/rtl/key_debounce.v) 在 25 MHz 下使用 `DEBOUNCE_CNT_MAX=250000`，约 10 ms 消抖，并产生单周期脉冲。
- `key_in_mode`：循环切换 `current_mode`；`key_in_up` / `key_in_down`：增加/减少二值化阈值，步长 4，范围 0–255；`key_in_led`：翻转 `led_mode_status`。
- `heart_beat_led` 在 DDR 初始化完成后按 `core_clk` 计数翻转；`hdmi_int_led` 表示 HDMI 发送端初始化完成。`led_significant_edge` 依赖 `cmos2_8_16bit` 的 `significant_edge_o`，默认选择 CMOS1 时没有对应边缘统计输入，详见限制。
- [`uart_tx.v`](10_HDMI_DDR3_OV5640_test/source/uart_tx.v) 位于 `source/` 下，实现 8N1 串行发送。顶层以 `BPS_NUM=217`、25 MHz 产生约 115200 bit/s，发送状态机在 `xy_valid_wire` 有效时依次发送 `distance`、`x_offset_wire`、`y_offset_wire`，每个量为 32 位、高字节先发。该模块语法与协议实现可见，但上游坐标没有接入真实缺陷检测结果。

### 4. 定位算法模块

- [`binocular_distance.v`](10_HDMI_DDR3_OV5640_test/source/rtl/binocular_distance.v)：根据左右 X 坐标求视差，按 `fx*B/disparity` 计算距离，参数默认 `FX_PIXEL=1749`、`B_MM=30`、视差有效范围 1–255。
- [`xy.v`](10_HDMI_DDR3_OV5640_test/source/rtl/xy.v)：模块名 `xy_offset_calculator`，按针孔模型用 `delta_u*z/fx`、`delta_v*z/fy` 计算物理偏移，内部使用整数/定点近似，默认 `U0=960`、`V0=540`、`FX=FY=1749`。
- 这两个模块只代表定位数学的硬件原型，标定参数需按实际镜头重新确定；并且顶层 `h_pos_o1/h_pos_o2/v_pos_o1/v_pos_o2` 没有驱动源，所以它们当前不构成从图像缺陷到三维坐标的可用闭环。

## 仓库结构

```text
.
├── README.md
├── docs/
│   ├── assets/report-cover.png
│   └── 智检定位系统-匿名公开版.pdf
└── 10_HDMI_DDR3_OV5640_test/
    ├── HDMI_DDR3_OV5640_test.pds       # Fabric Compiler 工程
    ├── hdmi_ddr_ov5640_top.fdc         # 引脚与时序约束
    └── source/
        ├── uart_tx.v                   # 8N1 UART 发送
        └── rtl/
            ├── hdmi_ddr_ov5640_top.v   # 顶层
            ├── cmos_8_16bit.v          # 采集拼接 + 图像处理
            ├── fram_buf.v / wr_buf.v / rd_buf.v / wr_ctrl.v / rd_ctrl.v
            ├── wr_cmd_trans.v / wr_rd_ctrl_top.v
            ├── power_on_delay.v / reg_config.v / i2c_com.v / iic_dri.v
            ├── ms72xx_ctl.v / ms7200_ctl.v / ms7210_ctl.v / sync_vg.v
            ├── key_debounce.v / binocular_distance.v / xy.v
            ├── pll/ · wr_fram_buf/ · rd_fram_buf/ · DDR3_50H/   # IP 及供应商源码
            └── osd_*.v / bin_to_bcd.v  # 随源码保留，当前 PDS 编译列表未引用
```

公开仓库只保留源码、约束、工程文件和匿名报告。原始归档中的综合/布局布线缓存、日志、旧约束备份、网表和 `.sbit` 比特流没有发布，原因包括体积、可重复构建，以及其中夹带的本机路径、主机名等环境信息。

源码目录中的部分文件注释采用 **GBK/GB18030** 编码（11 个 `.v` 文件），其余多为 UTF-8。为保持与原始工程一致，未对这些 RTL 做批量转码或逻辑改写；在不支持 GBK 的编辑器中打开出现乱码时，请切换文件编码，不要直接按 UTF-8 覆盖保存。

## 工具链与打开方式

| 项目 | 值 |
| --- | --- |
| FPGA 家族 / 器件 | Pango Logos / `PGL50H` |
| 速度等级 / 封装 | `-6` / `FBG484` |
| 开发工具 | Pango Design Suite（Fabric Compiler）**2022.1 build 99559** |
| 工程文件 | [`HDMI_DDR3_OV5640_test.pds`](10_HDMI_DDR3_OV5640_test/HDMI_DDR3_OV5640_test.pds) |
| 约束文件 | [`hdmi_ddr_ov5640_top.fdc`](10_HDMI_DDR3_OV5640_test/hdmi_ddr_ov5640_top.fdc) |
| 顶层模块 | `hdmi_ddr_ov5640_top` |

仓库地址：<https://github.com/Frantskip/FPGA-Defect-Detection-Localization>

```bash
git clone https://github.com/Frantskip/FPGA-Defect-Detection-Localization.git
```

1. 在具备合法授权、器件库完整的 Windows 环境安装 Pango Design Suite 2022.1；其他版本可能需要重新生成 PLL、FIFO、DDR3 等 IP。
2. 用 PDS 打开 [`HDMI_DDR3_OV5640_test.pds`](10_HDMI_DDR3_OV5640_test/HDMI_DDR3_OV5640_test.pds)，确认顶层为 `hdmi_ddr_ov5640_top`，目标为 `PGL50H-6-FBG484`。
3. 对照实际开发板核对 FDC 中的引脚、I/O 电平与时钟约束；约束与板上外设接线绑定，不能直接视为对任意 PGL50H 开发板通用。
4. 按 Compile → Synthesize → Device Map → Place & Route → Generate Bitstream 的顺序重新构建，再下载到板卡验证。公开仓库不附带可直接烧录的比特流。

常见硬件前提包括：带 DDR3 的 PGL50H 开发板、兼容的 OV5640 摄像头及连接线、HDMI 显示端，以及用于按键和 UART 观测的外部接线。仅用通用仿真器无法完整重建工程，因为 `GTP_*`、PLL、DDR3 PHY 等是厂商原语/IP。

## 构建记录与当前验证状态

以下是**原始本地归档中的历史记录**，不是本次公开整理重新跑出的结果：

- 2025-11-07 的 Fabric Compiler 2022.1 build 99559 运行日志显示，顶层完成了综合、布局布线并生成编程文件；根日志末尾出现 `Design 'hdmi_ddr_ov5640_top' has been placed and routed successfully.` 与 `Generating Programming File done.`。
- 该次综合/编译的警告中包含顶层 `key_pulse_down`、`significant_edge_from_cmos` 重复声明的提示；早期日志快照另有已修复/已失效端口引用错误，不能把整个 `pds.log` 当作一次干净构建的记录。
- 原归档的时序摘要（文件名 `hdmi_ddr_ov5640_top_timing_summary_after_hold_fix.txt`，未发布）开头仍为 `Design Summary : Some Constraints Violated.`：`ddrphy_clkin` 有 1 个保持时间失败端点，慢速角 WHS 约 `-0.303 ns`，快速角 WHS 约 `-0.271 ns`。因此不能宣称该版本已完成时序收敛或可长期稳定运行在目标频率。
- 本次发布整理**没有修改 RTL 功能，也没有安装 PDS、重新综合或上板测试**。已做的是源码/报告通读、文件清单与引用核对、敏感信息扫描、报告渲染复查及待发布 Git 树校验。
- 源码带有厂商 IP 自带的 testbench 和仿真脚本，但没有面向顶层“检测准确率 / 定位精度 / 帧率”的自检测试。报告中的性能数字属于原作者的竞赛文档陈述，未由本仓库复测。

## 实现边界与已知限制

请将本仓库定位为“可阅读、可继续开发的竞赛源码存档”。若需要对外声称某个完整功能已实现，应先解决以下问题：

1. **报告范围大于当前 RTL**。原报告描述了灰度、高斯、二值化、开运算、Sobel、单连通域筛选、缺陷分类、空间定位、OLED 显示、STM32/超声波测距等内容；当前 PDS 工程中未见完整实现的开运算、连通域筛选与缺陷分类模块，也没有 OLED、STM32、HC-SR04 的驱动或工程源码。当前像素算法集中在一个 `cmos_8_16bit.v` 中，报告中的实验照片可能来自不同迭代，不能仅凭它们认定本快照已实现所有功能。
2. **定位与串口上游断链**。顶层声明了 `h_pos_o1/h_pos_o2/v_pos_o1/v_pos_o2` 并连接到 `binocular_distance` / `xy_offset_calculator`，但仓库内没有任何逻辑驱动这些 wire；`cmos_8_16bit` 也没有缺陷中心坐标输出端口。因此当前没有“检测到的缺陷位置 → 视差 → XYZ → UART”的真实数据源。`xy_offset_calculator` 在复位后仍会产生内部 valid，这只能说明时序状态推进，不能说明坐标有效。
3. **双目/相机使能不完整**。顶层默认只使用 CMOS1，只有 CMOS1 接收到模式使能和二值化阈值按键；CMOS2 的处理使能未接。`key_thresh_up/down` 只连到二值化阈值，Sobel 阈值增/减输入在实例化处悬空，无法通过现有按键独立调节 Sobel 阈值。
4. **边缘报警 LED 的连线不对应当前输入**。`significant_edge_from_cmos` 仅取自 `cmos2_8_16bit.significant_edge_o`，而默认选择的是 CMOS1；按现有连线，`led_significant_edge` 无法可靠反映默认输入画面的边缘统计。`led_mode_status` 按键翻转与 `heart_beat_led` 心跳为独立逻辑。
5. **原报告自身存在数值/表述不一致**。例如摘要写“最小缺陷检测尺寸低于 10 mm×10 mm”，1.4 节却写“低于 10 cm×10 cm”；边缘叠加颜色和执行结果在不同章节也有差异。README 不把这些数值作为验收结论，匿名版报告除隐私外不改写技术内容。
6. **算法仍需完善与验证**。高斯窗口、Sobel 近似、坐标定点换算、跨时钟域处理都应按实际硬件重新仿真与标定；原工程没有提供可复现顶层精度结论的测试向量。重新使用前建议补齐自检测试、时序收敛与上板记录。

## 匿名化与隐私清理

公开仓库是从一个**全新的 Git 根提交**开始整理的，没有发布带个人信息的旧提交历史。清理原则是只移除与团队成员身份、设备环境有关的信息，不改变技术正文，也不删除公开文献作者或厂商源码中的通用版权注释。

- **作品报告作者姓名**：封面三行署名被整体替换为“匿名成员甲 / 匿名成员乙 / 匿名成员丙”。PDF 文本层重新生成，原姓名不只是被白色矩形覆盖；全文抽取与二进制复查均不含原署名。
- **PDF 文档属性**：清除了原始作者标识、WPS 创建者字段及 XMP；标题、主题、关键词改为中性项目描述，不保留可关联到个人的编号、邮箱或本机信息。
- **实验照片中的个人**：对报告中出现的手、衣袖、背景同学等人物区域做不可逆的高斯模糊后重新编码 JPEG，并从像素重新生成 PDF 中嵌图，不保留原始照片流或 EXIF。共替换 **7 张不同照片**，报告正文与文末汇总表（PDF 第 31–32 页）中引用同一照片的位置同步生效；其余电路板、屏幕画面和示意图保留。
- **构建日志、缓存与机器路径**：原始日志含本机用户目录、主机名和旧电脑名，部分源码辅助日志含供应商环境路径；这些 `.log`、生成缓存、旧约束备份、综合网表、比特流均不进入公开仓库。`.gitignore` 已覆盖这些产物，避免后续误提交。
- **Git 提交身份**：本地与远端提交使用 GitHub 账号的 noreply 地址，不使用私人邮箱；仓库公开元数据只包含 GitHub 用户名 `Frantskip`，不添加真实姓名、学校、学号或联系方式。

公开仓库中仍保留第三方 SDK 模板中的通用英文名/公司注释（如 `Meyesemi`）、公开参考文献的作者姓名，以及照片中无人的设备和工作台背景；它们属于署名/公开资料或非个人身份信息。如果你对某张照片中的设备标签或背景也有保密要求，请在再次分发前自行进一步裁剪。

## 作品报告预览

[匿名公开版作品报告 PDF](docs/智检定位系统-匿名公开版.pdf) 共 35 页，约 3.5 MB，保留原有目录、正文与实验图。以下为清理后的封面预览：

<img src="docs/assets/report-cover.png" alt="智检定位系统匿名公开版报告封面" width="420">

报告是竞赛文档原稿的匿名副本，包含原作者的展望、性能陈述和尚未在 RTL 中兑现的部分，不应把报告中的每个功能或数字当作本仓库当前可运行功能的证明。技术事实以源码为准，工程现状以[实现边界与已知限制](#实现边界与已知限制)为准。

## 第三方代码与许可

本仓库**没有添加统一的开源许可证**。工程依赖或包含 Pango 生成的 IP 源码、DDR3/PHY/PLL/FIFO 源码及厂商模板代码，其版权与使用条件仍归各自权利人；公开可见不等于获得商业再分发或芯片量产授权。使用、修改或再发布前，请遵守 Pango 及相关 IP 的许可条款，并自行确认竞赛作品资料的公开授权范围。

报告、图片及团队原创 RTL 的权利归原权利人所有。若需为原创部分增加开源许可证，建议先区分团队自有代码与厂商生成/派生代码，再分别标明适用范围。

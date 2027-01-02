/* ============================================================================
 * Board 层 —— 板级硬件适配（整个项目唯一直接操作引脚/寄存器的层）
 *
 * 干什么：把「芯片引脚 + 外设」封装成上层能用的函数，是硬件和逻辑之间的桥。
 *   - 所有引脚、通道、编译开关，都集中用下面的 BOARD_* 宏定义，改接法只动这里；
 *   - 对外提供两类函数：初始化（board_xxx_init）和 读/写（board_xxx_*）；
 *   - 全项目统一时间戳 board_micros() 也在这里（TIM6 时基）。
 *
 * 分层关系（单向依赖，往下引用）：
 *   main.c ──调用──> 本层(初始化硬件) + Core 各头文件(跑逻辑)
 *   board.c ──借用──> Core 里的类型/常量/接口定义（PD42Bus、Imu660RaBus 等）
 *   Core 层源文件 ──只依赖自己，不碰寄存器，可在电脑上单独测试。
 *
 * 注意：本层是 F407 特有写法最集中的地方（AF 复用、SYSCFG、双 CAN、硬件 I2C、
 * 32 位定时器），与 STM32F103 的标准库差异都在各函数处标注。
 * ============================================================================
 */
#ifndef GC_BOARD_H
#define GC_BOARD_H
#include "wire.h"
#include "pd42.h"
#include "imu660ra.h"
#include "encoder.h"
#ifndef BOARD_CHASSIS_ENABLE
#define BOARD_CHASSIS_ENABLE 0
#endif
#define BOARD_CAPABILITIES 1u
#ifndef BOARD_IMU_ENABLE
#define BOARD_IMU_ENABLE 1 /* 硬件 I2C1：PB6=SCL / PB7=SDA（AF4）；IMU660RA 地址由探测得出 */
#endif

/* ---- 独立里程计编码器（PD-1503-ENC ABZ，TIM 编码器接口模式四倍频）----
 * 2026-12-07 冻结（见 引脚使用表.md）：
 *   ENC1 = TIM3 CH1/CH2（PB4/PB5，AF2，16 位），Z = PD0（EXTI0）；
 *   ENC2 = TIM5 CH1/CH2（PA0/PA1，AF2，32 位），Z = PC1（EXTI1）。
 * 纯输入、内部上拉：编码器未供电时 A/B 同为高，不产生伪计数；本模块不驱动外部器件。
 * Z 相（每转 1 个脉冲）走外部中断，不做定时器输入捕获。 */
#ifndef BOARD_ENC_ENABLE
#define BOARD_ENC_ENABLE 1
#endif
#define BOARD_ENC_COUNT     2
#define BOARD_ENC1_TIM      TIM3
#define BOARD_ENC1_PORT     GPIOB
#define BOARD_ENC1_PINS     (GPIO_Pin_4 | GPIO_Pin_5)
#define BOARD_ENC1_AF       GPIO_AF_TIM3
#define BOARD_ENC1_MASK     0x0000FFFFu
#define BOARD_ENC1_Z_PORT   GPIOD
#define BOARD_ENC1_Z_PIN    GPIO_Pin_0
#define BOARD_ENC2_TIM      TIM5
#define BOARD_ENC2_PORT     GPIOA
#define BOARD_ENC2_PINS     (GPIO_Pin_0 | GPIO_Pin_1)
#define BOARD_ENC2_AF       GPIO_AF_TIM5
#define BOARD_ENC2_MASK     0xFFFFFFFFu
#define BOARD_ENC2_Z_PORT   GPIOC
#define BOARD_ENC2_Z_PIN    GPIO_Pin_1

/* ---- CAN1（电机总线）只读轮询开关（默认关）----
 * 打开后会按 1..4 号地址轮询四轮电机轴 RPM，只读状态、不发速度/使能。
 * 必须有驱动器在线并会 ACK，否则重发会让总线进 bus-off；台架无驱动器时保持 0。 */
#ifndef BOARD_CAN_SCHED_ENABLE
#define BOARD_CAN_SCHED_ENABLE 0
#endif

/* ---- 舵机 PWM（TIM2，50Hz，0.5–2.5ms 对应 0–270°）----
 * 2026-12-07 冻结（见 引脚使用表.md）：三路全 270° 舵机，同一定时器 TIM2：
 *   CH1=PA15（云台，AF1）、CH2=PB3（夹爪，AF1）、CH3=PB10（后转盘，AF1）。
 * PA15(JTDI)/PB3(JTDO) 是 JTAG 脚：F407 无 SWJ_CFG 寄存器，配置成 AF1 后
 * 自动脱离 JTAG（ST-Link 仍走 SWD，不受影响）。
 * 计数时钟 500kHz、周期 10000 计数，角度换算见 Core/servo.h。
 * 换引脚只改这里的宏与 board.c 的 board_servo_init()，不碰 Core 逻辑。 */
#ifndef BOARD_SERVO_ENABLE
#define BOARD_SERVO_ENABLE 0
#endif
#define BOARD_SERVO_TIM      TIM2
#define BOARD_SERVO1_GPIO    GPIOA
#define BOARD_SERVO1_PIN     GPIO_Pin_15
#define BOARD_SERVO1_AF      GPIO_AF_TIM2
#define BOARD_SERVO1_CHANNEL TIM_Channel_1
#define BOARD_SERVO2_GPIO    GPIOB
#define BOARD_SERVO2_PIN     GPIO_Pin_3
#define BOARD_SERVO2_AF      GPIO_AF_TIM2
#define BOARD_SERVO2_CHANNEL TIM_Channel_2
#define BOARD_SERVO3_GPIO    GPIOB
#define BOARD_SERVO3_PIN     GPIO_Pin_10
#define BOARD_SERVO3_AF      GPIO_AF_TIM2
#define BOARD_SERVO3_CHANNEL TIM_Channel_3

/* ---- 蓝牙（HC-05 V3，USART2 PA2=TX / PA3=RX + PC0=EN 使能）----
 * 2026-12-07 冻结（见 引脚使用表.md）：急停/遥控附加通道。
 * HC-05 V3（固件 3.0-8）实测仅支持基础 AT 指令（AT/RESET/VERSION/ORGL/ADDR/NAME/
 * UART/CMODE/BIND/RMAAD/STATE/DISC，见 docs 蓝牙指令实测记录），用作透明串口从机；
 * 主从搜索类指令（INQ/LINK/INIT 等）全部不支持，配对码设置无效（保持默认 1234）。
 * PC0 接模块 EN(KEY) 脚：高 = AT 命令模式，低/悬空 = 常规透传模式（从机，被动连接）。
 * 模块复位/断电时 EN 脚随 MCU 复位浮空 → 常规模式，默认安全。
 * 工作波特率默认 9600（V3 出厂值）；进 AT 模式时经典模块锁 38400，测试固件可在线切换。 */
#ifndef BOARD_BT_ENABLE
#define BOARD_BT_ENABLE 0 /* 比赛链路不使用蓝牙。诊断模式 3 仍可显式启用。 */
#endif
#ifndef BOARD_BT_BAUD
#define BOARD_BT_BAUD 9600
#endif
#define BOARD_BT_PORT      GPIOA
#define BOARD_BT_PINS      (GPIO_Pin_2 | GPIO_Pin_3)
#define BOARD_BT_AF        GPIO_AF_USART2
#define BOARD_BT_EN_PORT   GPIOC
#define BOARD_BT_EN_PIN    GPIO_Pin_0

/* ---- 屏幕（淘晶驰 TJC 串口屏，UART4 PC10=TX / PC11=RX，AF8，9600-8-N-1）----
 * 2026-12-07 冻结（见 引脚使用表.md）：任务码与计数显示。
 * 纯输出：F407 发淘晶驰 ASCII 指令 + 0xFF×3 结束符给屏，屏不回数据
 * （非触摸屏 bkcmd=2 只回错误码，合法指令静默），故只配 TX、不配 RX 中断。
 * 屏的界面布局（控件名/位置/字库）由上位机工程决定，F407 只发指令改控件内容。 */
#ifndef BOARD_LCD_ENABLE
#define BOARD_LCD_ENABLE 1
#endif
#define BOARD_LCD_UART    UART4
#define BOARD_LCD_BAUD    9600
#define BOARD_LCD_PORT    GPIOC
#define BOARD_LCD_PINS    (GPIO_Pin_10 | GPIO_Pin_11)
#define BOARD_LCD_AF      GPIO_AF_UART4

/* ---- USB OTG_FS（PA11=DM / PA12=DP，AF10）----
 * 开关分两层：
 *   BOARD_USB_ENABLE —— 编译 USB CDC 驱动并作为正式主链路（默认 1）。
 *                       USB 未配置时等待。纯串口台架可改 0，再使用 USART1；
 *   BOARD_USB_TEST  —— 用测试 main 替换正式 main（默认 0）：
 *     1 = 回环测试（发什么收什么，验证枚举与双向通路）；
 *     2 = 舵机指令测试（模拟 Pi：CDC 收 "s<角度>\n" 驱动舵机，需 BOARD_SERVO_ENABLE=1）；
 *     3 = 蓝牙历史测试（需 BOARD_BT_ENABLE=1）；
 *     4 = 编码器测试（CDC 每 200ms 上报两路编码器计数/Z相/里程，"r" 清零）；
 *     5 = IMU 测试（CDC 每 200ms 上报角速度/加速度/温度，直接初始化 I2C1）；
 *     6 = PC 发起的六电机 CAN 只读通信测试；
 *     7 = 地址 1 单台空载转速台架，显式启动一次，完成后锁定。
 *     8 = 六电机只读/压力诊断及单次空载组转速测试。
 *     9 = 综合台架（CAN6、IMU、编码器、舵机、串口屏）。
 * 板级约束（见引脚使用表）：OTG_FS 只用 PA11/PA12；SOF(PA8)/VBUS(PA9)/
 * ID(PA10) 归舵机与 USART1，VBUS 检测必须保持禁用（usb_conf.h）。 */
#ifndef BOARD_USB_ENABLE
#define BOARD_USB_ENABLE 1
#endif
#ifndef BOARD_USB_TEST
#define BOARD_USB_TEST 0
#endif
#ifndef BOARD_DUAL_MODE
#define BOARD_DUAL_MODE 0
#endif
#define BOARD_HAS_BENCH (BOARD_USB_TEST == 9 || BOARD_DUAL_MODE)
#if BOARD_DUAL_MODE
#include "boot_mode.h"
#if !BOARD_CHASSIS_ENABLE || !BOARD_SERVO_ENABLE
#error "DualMode requires chassis and bench hardware"
#endif
#endif
/* 双模式只在选档后初始化 I2C。外设复位时也按锁定的选档恢复同一速率。
 * 保留编译期覆盖，便于同一线束作对照。 */
#ifndef BOARD_IMU_I2C_KHZ
#if BOARD_DUAL_MODE
#define BOARD_IMU_I2C_KHZ (boot_mode_role() == BOOT_CHASSIS ? 100u : 50u)
#elif BOARD_CHASSIS_ENABLE
#define BOARD_IMU_I2C_KHZ 100u
#else
#define BOARD_IMU_I2C_KHZ 50u
#endif
#endif
/* DualMode 底盘仅在 IMU 出错时记录现有 imufail，周期汇总留给诊断构建。 */
#ifndef BOARD_IMU_TRACE
#define BOARD_IMU_TRACE BOARD_DUAL_MODE
#endif
/* USB 主循环和综合台架专用。旧的 USART1 二进制模式独占同一 DMA 流。 */
#define BOARD_UART_LOG (BOARD_USB_ENABLE && (BOARD_USB_TEST == 0 || BOARD_USB_TEST == 9))
#if BOARD_UART_LOG
void board_log_write(const char *line);  /* 主循环调用，一条可打印 ASCII，允许末尾 CRLF */
int board_log_service(uint32_t now);    /* 非阻塞。启动及以后每秒返回一次 1 */
#endif
#if BOARD_CHASSIS_ENABLE && (BOARD_USB_TEST || BOARD_CAN_SCHED_ENABLE || (BOARD_SERVO_ENABLE && !BOARD_DUAL_MODE) || BOARD_BT_ENABLE || !BOARD_USB_ENABLE || !BOARD_IMU_ENABLE || !BOARD_LCD_ENABLE || !BOARD_ENC_ENABLE)
#error "Chassis requires USB, IMU, LCD, encoder and exclusive ownership of CAN1"
#endif
#if BOARD_USB_TEST && !BOARD_USB_ENABLE
#error "BOARD_USB_TEST requires BOARD_USB_ENABLE=1"
#endif
#if BOARD_USB_TEST == 2 && !BOARD_SERVO_ENABLE
#error "BOARD_USB_TEST=2 (servo command test) requires BOARD_SERVO_ENABLE=1"
#endif
#if BOARD_USB_TEST == 3 && !BOARD_BT_ENABLE
#error "BOARD_USB_TEST=3 (bluetooth test) requires BOARD_BT_ENABLE=1"
#endif
#if BOARD_USB_TEST == 4 && !BOARD_ENC_ENABLE
#error "BOARD_USB_TEST=4 (encoder test) requires BOARD_ENC_ENABLE=1"
#endif
#if BOARD_USB_TEST == 9 && (!BOARD_IMU_ENABLE || !BOARD_ENC_ENABLE || !BOARD_LCD_ENABLE || !BOARD_SERVO_ENABLE || BOARD_CAN_SCHED_ENABLE || BOARD_BT_ENABLE)
#error "Use build-407.ps1 -BenchAll for the integrated bench configuration"
#endif

/* ---- 初始化与系统 ---- */
/* 总初始化：系统时钟、TIM6 时基、随机数、日志串口 USART1、看门狗。main 最开始调用。 */
void board_init(void);
/* 返回上电以来的微秒数（TIM6 1MHz 时基 + 溢出扩展 32 位）。全项目延时/时间戳都靠它。 */
uint32_t board_micros(void);
/* 读本次上电的随机 ID（RNG 生成），用于识别"这次启动"，安全核心靠它防旧会话重放。 */
uint32_t board_boot_id(void);

/* ---- 收发（USB CDC，或编译选择 USART1 台架模式）---- */
/* 返回 1=取到，0=空或 USB 暂未配置。 */
int board_rx_byte(uint8_t *byte);
/* 取走并清零"接收故障"标志（溢出/帧错误/缓冲环满）。 */
uint16_t board_take_rx_fault(void);
/* 读当前硬件故障位（接收故障 + 平台/发送故障），只读不清零。 */
uint16_t board_live_faults(void);
/* 发一帧。返回 1=成功入队，0=忙或 USB 暂未配置，-1=发送故障。 */
int board_tx(const WireFrame *f);
/* 喂独立看门狗（IWDG），主循环周期性调用，防止程序卡死不复位。 */
void board_watchdog_feed(void);

/* ---- 编码器（TIM3/TIM5 编码器接口模式，纯输入）---- */
/* 初始化两路编码器：A/B 四倍频计数 + Z 相外部中断。 */
void board_encoder_init(void);
/* 读第 index 路编码器的原始计数值（index 0/1 → ENC1/ENC2）。 */
uint32_t board_encoder_raw(int index);
/* 返回第 index 路计数器位宽掩码（16 位 0xFFFF / 32 位 0xFFFFFFFF），给回绕换算用。 */
uint32_t board_encoder_mask(int index);
/* 读第 index 路编码器 Z 相脉冲累计数（每转 +1，可用于归零/打滑检测）。 */
uint32_t board_encoder_z(int index);

#if BOARD_SERVO_ENABLE
/* ---- 舵机（TIM2 三路 PWM）---- */
/* 初始化三路舵机 PWM（比较值 0 = 无脉冲、舵机脱力），board_init 之后调用。 */
void board_servo_init(void);
/* 设某一路舵机的计数比较值：channel 0/1/2 → CH1/CH2/CH3。角度→计数用 Core/servo.h。 */
void board_servo_set_counts(int channel, unsigned counts);
#endif

/* ---- IMU（硬件 I2C1）---- */
/* 返回 IMU660RA 使用的 I2C 总线接口（含 read/write 回调，由硬件 I2C1 实现）。 */
Imu660RaBus board_imu_bus(void);
#if BOARD_USB_TEST == 5 || BOARD_IMU_TRACE
typedef struct {
    uint16_t wait_flag, sr1, sr2;
    uint8_t lines; /* bit 0 = SCL, bit 1 = SDA, sampled before abort */
    uint8_t address_byte, rx_left; /* Last address sent this transaction; unread data bytes. */
} BoardImuFault;
const BoardImuFault *board_imu_last_fault(void);
uint8_t board_imu_line_levels(void);
uint32_t board_imu_berr_cleared(void);
uint32_t board_imu_read_retries(void);
uint32_t board_imu_arlo_retries(void);
uint32_t board_imu_arlo_recovered(void);
uint32_t board_imu_clear_attempts(void);
uint32_t board_imu_clear_ok(void);
#endif

#if BOARD_BT_ENABLE
/* ---- 蓝牙（HC-05 V3，USART2 + PC0=EN）---- */
/* 初始化 USART2（9600-8-N-1，RXNE 中断 + 环形缓冲）与 PC0 使能脚（默认低=常规模式），
 * board_init 之后调用。 */
void board_bluetooth_init(void);
/* 从蓝牙接收环取一个字节。返回 1=取到，0=空。 */
int board_bt_rx_byte(uint8_t *byte);
/* 取走并清零蓝牙接收故障标志（溢出/帧错误），返回值为故障计数。 */
unsigned board_bt_take_rx_fault(void);
/* 阻塞发送 len 字节给蓝牙模块（9600 下约 1ms/字节）。 */
void board_bt_tx_bytes(const char *data, unsigned len);
/* 阻塞发送以 0 结尾的字符串给蓝牙模块。 */
void board_bt_tx_str(const char *s);
/* 控制模块 EN 脚：1=高（AT 命令模式），0=低（常规透传模式）。 */
void board_bt_set_en(int high);
/* 在线切换 USART2 波特率（9600/38400/115200），收发参数保持 8-N-1。 */
void board_bt_set_baud(uint32_t baud);
#endif

#if BOARD_LCD_ENABLE
/* ---- 屏幕（UART4 → 淘晶驰 TJC）---- */
void board_lcd_init(void);              /* 初始化 UART4（9600-8-N-1，只 TX），board_init 之后调用 */
int board_lcd_try_write(uint8_t byte);  /* TXE 可写才发送一个字节，返回 1 */
int board_lcd_tx_idle(void);            /* TC，最后一位已发完 */
#endif

#if BOARD_USB_ENABLE
/* ---- USB CDC（Pi↔F407 主数据链路）---- */
void board_usb_init(void);      /* USBD_Init + CDC 类；在 board_init 之后调用 */
int board_usb_configured(void); /* 主机完成 SET_CONFIGURATION 后为 1（诊断用） */
#endif

/* ---- 电机 CAN1（PB8=RX / PB9=TX，AF9，500kbps 扩展帧）---- */
/* 返回 PD42 电机使用的 CAN 总线接口（send/poll/abort 回调，由 CAN1 实现）。 */
PD42Bus board_can_bus(void);
uint32_t board_can_esr(void);
/* CAN 接收帧累计数（诊断旁证：IMU 抓包用它判断 I2C 失败是否与 CAN 活动同期）。 */
uint32_t board_can_rx_count(void);
#if BOARD_HAS_BENCH
/* 装车台架动作闸门：只允许机械臂 5/6 轴（标准帧）。返回 0 表示地址不在白名单。 */
int board_can_action_arm(uint8_t address);
void board_can_action_disarm(void);
#endif
/* 初始化 CAN1 外设 + 接收过滤器。返回 1=成功，0=失败（如 APB1 不是 42MHz）。 */
int board_can_init(void);
/* CAN1 收包：从 FIFO0 取一帧（最多 8 字节载荷）。返回 1=取到，0=无帧，-1=总线关闭。 */
int board_can_read(uint32_t *id, int *extended, int *remote, uint8_t *data, uint8_t *len);
#if BOARD_USB_TEST == 6 || BOARD_USB_TEST == 8 || BOARD_HAS_BENCH
/* 私有协议只读探测。标准帧地址 1..127，扩展帧地址 1..15。 */
int board_can_probe_start(uint8_t address, int extended, uint8_t function);
uint32_t board_can_tsr(void);
#endif
#if BOARD_USB_TEST == 6 || BOARD_USB_TEST == 8
int board_can_probe_bitrate(unsigned kbps);
#endif
#endif

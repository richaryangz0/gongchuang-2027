/* ============================================================================
 * pd42 —— PD42S1 步进电机驱动器的 CAN 协议帧适配（纯逻辑，可在电脑上测试）
 *
 * 干什么：按 ALIENTEK PD42S1 驱动器的厂家协议，把「设速度/使能/读转速/读PID」等
 * 操作打包成 CAN 帧字节（帧头 0xC5、尾 0x5C、校验和），并把回帧解析出来。
 *
 * 两层：
 *   - pd42_xxx 构造/解析「帧内容」，纯字节操作，可在电脑上测试；
 *   - pd42_transaction_xxx 是「单笔 CAN 事务」状态机（发→等 ACK→收），
 *     它只通过 PD42Bus 抽象接口收发，具体发 CAN 的实现在 Board 层。
 * 厂家协议归 ALIENTEK 所有；本文件只做格式适配，不解释厂家内部参数含义。
 * ============================================================================
 */
#ifndef GC_PD42_H
#define GC_PD42_H
#include <stdint.h>
#define PD42_MAX_PACKET 24u   /* 动作和常规查询。长参数回包只在 CanProbe 分配。 */
#define PDXX_DRIVE_REPLY 50u  /* §4.3.19 字段表到 Byte45，旧例为 Byte32 */
#define PD42_MAX_FRAGS 3u     /* 发送邮箱数，独立于接收分片数 */
/* 事务状态 */
enum { PD42_IDLE = 0, PD42_TX = 1, PD42_ACK = 2, PD42_OK = 3, PD42_ERROR = 4 };
enum { PD42_ACK_TIMEOUT = 1, PD42_TX_TIMEOUT, PD42_TX_FAILED, PD42_BAD_STATUS };
/* 一帧请求：bytes=帧字节, len=发送长度, reply_len=期望回帧长度 */
typedef struct {
    uint8_t bytes[18], len, reply_len;
} PD42Request;
/* CAN 总线抽象接口：纯逻辑只对着这三个回调编程，具体发 CAN 在 Board 层实现 */
typedef struct {
    void *ctx;
    int (*send)(void *ctx, uint32_t id, const uint8_t *data, uint8_t n); /* 发一帧，返回邮箱号；满则 -1 */
    int (*poll)(void *ctx, int mailbox); /* 查发送结果：-1失败 0进行中 1成功 */
    void (*abort)(void *ctx, int mailbox); /* 取消某笔发送 */
} PD42Bus;
/* 单笔 CAN 事务的全部状态 */
typedef struct {
    PD42Bus bus;
    PD42Request request;
    uint32_t tx_id, rx_id, started_us, fragment_us, completed_us;
    uint8_t bench_poll; /* 仅综合台架允许在总截止内先查看邮箱完成位 */
    uint8_t state, pos, rx_len, extended, reply[PD42_MAX_PACKET], failure;
    /* ---- 分片排队 ----
     * 整帧一次排进多个 CAN 邮箱，由控制器连续发送。若一片一片等上一片“发送完成”
     * 再发下一片，帧内间隔就等于主循环周期（I2C 采样等阻塞可达 2 ms），超过手册
     * 4.1 第 6 条的“字节间隔不超过 1 个字节周期”，驱动器会判帧尾错误（0xE3）。 */
    int8_t mb[PD42_MAX_FRAGS];     /* 在途邮箱号，按发送顺序 */
    uint8_t mb_len[PD42_MAX_FRAGS];/* 每个在途分片的字节数 */
    uint8_t mb_count;              /* 在途邮箱数 */
    uint8_t queued_end;            /* 已交给总线的字节数 */
    /* ---- 分片与回包时序诊断（只观测，不参与判定）---- */
    uint32_t frag_sent_us[PD42_MAX_FRAGS];  /* 每片交给总线的时刻，相对 started_us */
    uint32_t frag_done_us[PD42_MAX_FRAGS];  /* 每片发送完成的时刻，相对 started_us */
    uint32_t early_us;      /* 未进入 ACK 就收到合法回包的到达时刻，相对 started_us */
    uint8_t frags;          /* 已成功交给总线的分片数 */
    uint8_t frags_done;     /* 已确认发送完成的分片数 */
    uint8_t early_state;    /* 收到上面那包时的状态；0 表示没有早到回包 */
    uint8_t early_sent;     /* 收到上面那包时已交给总线的字节数 */
    uint8_t early_count;    /* 早到回包累计次数 */
} PD42Transaction;
/* ---- 构造请求帧（返回 1=成功，0=参数非法）---- */
int pd42_speed_mode(PD42Request *r, uint8_t address);  /* 设为速度模式 */
int pd42_speed(PD42Request *r, uint8_t address, float signed_rpm, uint8_t acceleration); /* 设速度 */
int pd42_read_pid(PD42Request *r, uint8_t address);    /* 读 PID 参数 */
int pd42_write_pid(PD42Request *r, uint8_t address, uint32_t p, uint32_t i, uint32_t d); /* 写 PID */
int pd42_read_rpm(PD42Request *r, uint8_t address);    /* 读电机轴转速 */
int pd42_enable(PD42Request *r, uint8_t address, int enable); /* 使能/失能 */
int pd42_brake(PD42Request *r, uint8_t address);       /* 刹车 */
int pdxx_position_mode(PD42Request *r, uint8_t address);
/* 0x62 设置工作模式（§4.3.22）：0 通信位置 / 1 通信速度 / 2 通信力矩 / 3 脉冲 /
 * 4 脉宽位置 / 5 脉宽速度 / 6 脉宽力矩 / 7 回零。是否必须先切换到 7 未经实测确认。 */
int pdxx_set_mode(PD42Request *r, uint8_t address, uint8_t mode);
int pdxx_position(PD42Request *r, uint8_t address, uint8_t reverse, uint8_t acceleration,
                  uint16_t rpm, uint32_t position);
/* 0xF3 相对位置（受限点动）。方向由 reverse 表达，位移取绝对值，与 0xF2 同布局。
 * 单次位移上限由调用方（台架命令层）另行限制，构造层只做协议合法性与 51200 转计数。 */
int pdxx_rel_position(PD42Request *r, uint8_t address, uint8_t reverse, uint8_t acceleration,
                      uint16_t rpm, uint32_t delta);
int pdxx_home_config(PD42Request *r, uint8_t address, uint8_t side, uint8_t reverse, uint32_t rpm);
/* 91h 的电流字段以 mA 大端编码。有限位模式下厂家未承诺其作为保护电流。 */
int pdxx_home_config_ma(PD42Request *r, uint8_t address, uint8_t side, uint8_t reverse,
                        uint32_t rpm, uint16_t current_ma);
int pdxx_home_trigger(PD42Request *r, uint8_t address, uint8_t mode);
int pdxx_home_abort(PD42Request *r, uint8_t address);
/* 0x94 读参数包：回复 23 B，字段含义须对照驱动器实际版本核验后再采信。 */
int pdxx_read_params(PD42Request *r, uint8_t address);
/* 0x95 设回零/动作超时（毫秒）。0x99 限位功能开关。0x97 上电自动回零（台架不默认开启）。 */
int pdxx_set_timeout(PD42Request *r, uint8_t address, uint32_t ms);
int pdxx_limit_config(PD42Request *r, uint8_t address, int enable);
int pdxx_auto_home(PD42Request *r, uint8_t address, int enable);
/* 0xF8 将当前位置角度、位置误差和累计脉冲清零。不运动，用于手动摆位后立原点。 */
int pdxx_clear_position(PD42Request *r, uint8_t address);
/* 0xF9 解除堵转保护。0xFB 清除状态（堵转/刹车/失能）。均不产生运动。 */
int pdxx_clear_stall(PD42Request *r, uint8_t address);
int pdxx_clear_status(PD42Request *r, uint8_t address);
/* 0x90 / 0x98 设置左 / 右限位原点位置（int32，51200 = 一圈）。 */
int pdxx_set_origin(PD42Request *r, uint8_t address, int right, uint32_t position);
/* 比赛台架仅开放已列出的只读功能。反馈校验后输出原厂单位。 */
int pdxx_read_match(PD42Request *r, uint8_t address, uint8_t function);
int pdxx_read_match_reply(const PD42Request *r, const uint8_t *data, uint8_t length,
                          int32_t *value);
/* ---- 解析回帧 ---- */
int pd42_reply_pid(const uint8_t reply[18], uint32_t *p, uint32_t *i, uint32_t *d); /* 解析 PID 回帧 */
int16_t pd42_reply_rpm(const uint8_t reply[8]);        /* 解析转速回帧 */
/* 诊断口读 RPM 回包。1=成功，-1=驱动器拒绝，0=地址/格式/校验不匹配。 */
int pd42_probe_rpm_reply(const uint8_t *p, uint8_t n, uint8_t address, int16_t *rpm);
/* ---- 单笔 CAN 事务状态机 ---- */
void pd42_transaction_init(PD42Transaction *t, PD42Bus bus, uint32_t now); /* 初始化（重置状态） */
int pd42_begin(PD42Transaction *t, uint32_t tx_id, uint32_t rx_id, const PD42Request *r,
               uint32_t now); /* 启动一笔事务，合法返回 1 */
void pd42_tick(PD42Transaction *t, uint32_t now);      /* 推进状态机（发分片/查超时/收） */
int pdxx_begin_standard(PD42Transaction *t, uint32_t tx_id, uint32_t rx_id,
                        const PD42Request *r, uint32_t now);
void pd42_receive(PD42Transaction *t, uint32_t id, int extended, int remote, const uint8_t *p,
                  uint8_t n, uint32_t now);            /* 喂回帧字节，匹配则置 OK */
void pd42_cancel(PD42Transaction *t, uint32_t now);    /* 取消当前事务，置错误（锁存） */
#endif

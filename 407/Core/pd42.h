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
#define PD42_MAX_PACKET 18u   /* 一帧最大字节数（含帧头尾和校验） */
#define PD42_MAX_FRAGS 3u     /* 一帧最多拆几个标准 CAN 帧（8+8+2） */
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
    uint8_t state, pos, fragment_len, rx_len, extended, reply[18], failure;
    int mailbox;
    /* ---- 分片与回包时序诊断（只观测，不参与判定）----
     * 超过 8 字节的指令必须拆成多个标准 CAN 帧，两片之间的间隔由主循环决定。
     * PD42 手册 4.1 第 6 条要求字节间隔不超过 1 个字节周期（500 kbps 下 20 µs），
     * 主循环里 I2C 采样等阻塞会让间隔变长。这里只记录时间戳，供首错现场区分
     * “驱动器嫌分片间隔太长”和“回包根本没来”。 */
    uint32_t frag_sent_us[PD42_MAX_FRAGS];  /* 每片交给总线的时刻，相对 started_us */
    uint32_t frag_done_us[PD42_MAX_FRAGS];  /* 每片发送完成的时刻，相对 started_us */
    uint32_t early_us;      /* 未进入 ACK 就收到合法回包的到达时刻，相对 started_us */
    uint8_t frags;          /* 已成功交给总线的分片数 */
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
int pdxx_position(PD42Request *r, uint8_t address, uint8_t reverse, uint8_t acceleration,
                  uint16_t rpm, uint32_t position);
int pdxx_home_config(PD42Request *r, uint8_t address, uint8_t side, uint8_t reverse, uint32_t rpm);
int pdxx_home_trigger(PD42Request *r, uint8_t address, uint8_t mode);
int pdxx_home_abort(PD42Request *r, uint8_t address);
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

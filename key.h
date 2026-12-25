#ifndef __KEY_H__
#define __KEY_H__

/*
 * 独立按键组件：边沿中断 → 消抖 → 长/短按状态机 → 事件回调。
 *
 * 流程（每个按键独立状态机）：
 *   边沿中断（只投递"有边沿"标记）→ key 任务重排该键的消抖定时（每个边沿都重置）→
 *   静默满 KEY_DEBOUNCE_MS 后读电平确认状态，电平未变视为毛刺丢弃 →
 *     按下沿：武装长按定时，出 KEY_EVT_PRESSED
 *       长按到期：出 KEY_EVT_LONG（此后松手出 KEY_EVT_LONG_RELEASE）
 *       松手沿：长按已触发出 KEY_EVT_LONG_RELEASE，否则出 KEY_EVT_CLICK
 *   事件统一由 key 任务按先后顺序送给已注册的消费者。
 *
 * 板级无关：按键表由 key_init() 的参数传入（GPIO、按下电平、名字），本组件不包含
 * 任何具体板子的键位。按键的 GPIO 中断服务（ESP_INTR_FLAG_IRAM）由本组件安装一次，
 * 其它模块的 GPIO 中断可挂在同一服务上（如 lora 的 DIO1，须在本组件初始化之后）。
 * key_init() 会自动注册一个日志观察者，把每个按键动作以 DEBUG 级别打印（tag "key"，
 * 本模块的 tag 运行期单独提到 DEBUG）；其他消费者通过 key_register_cb() 注册，
 * 排在日志观察者之后。
 */

#include <stdbool.h>
#include <stddef.h>
#include "esp_err.h"

/* 消抖静默期(ms)：边沿后电平保持稳定满此时长才确认状态 */
#define KEY_DEBOUNCE_MS (30)
/* 长按判定时长(ms)：按住满此时长触发 KEY_EVT_LONG */
#define KEY_LONG_MS (1000)

/* 按键配置：GPIO 编号、按下电平、名字。name 指针被组件留存，须指向常量字符串 */
typedef struct {
    int gpio;               /* GPIO 编号 */
    bool active_low;        /* true: 按下为低（组件配上拉）；false: 按下为高（组件配下拉） */
    const char *name;
} key_config_t;

typedef enum {
    KEY_EVT_PRESSED = 0,   /* 按下沿（消抖后） */
    KEY_EVT_CLICK,         /* 短按：松手时未满长按时长，松手即刻触发 */
    KEY_EVT_LONG,          /* 长按：按住满 KEY_LONG_MS 时刻触发，不等松手 */
    KEY_EVT_LONG_RELEASE,  /* 长按后的松手 */
} key_evt_t;

typedef struct {
    size_t index;          /* 按键序号（key_init 传入的表下标） */
    const char *name;      /* 按键名（配置表定义） */
    key_evt_t evt;
} key_event_t;

typedef void (*key_cb_t)(const key_event_t *evt, void *arg);

/* 初始化：逐键配置 GPIO / 中断 / 定时器，并创建 key 任务。configs 为按键表
 * （组件内部拷贝，调用方的存储可立即释放），count 为按键数（1~255）。
 * key_init() 之后 KEY_STARTUP_FILTER_MS 内的事件一律丢弃 */
esp_err_t key_init(const key_config_t *configs, size_t count);

/* 注册事件消费者：回调在 key 任务上下文执行，须轻量；
 * 槽位上限 4，其中 1 个已由默认日志观察者占用 */
void key_register_cb(key_cb_t cb, void *arg);

#endif

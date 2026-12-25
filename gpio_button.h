#ifndef __GPIO_BUTTON_H__
#define __GPIO_BUTTON_H__

/*
 * 独立按键组件：边沿中断 → 消抖 → 长/短按状态机 → 事件回调。
 *
 * 流程（每个按键独立状态机）：
 *   边沿中断（只投递"有边沿"标记）→ gpio_button 任务重排该键的消抖定时（每个边沿都重置）→
 *   静默满 GPIO_BUTTON_DEBOUNCE_MS 后读电平确认状态，电平未变视为毛刺丢弃 →
 *     按下沿：武装长按定时，出 GPIO_BUTTON_EVT_PRESSED
 *       长按到期：出 GPIO_BUTTON_EVT_LONG（此后松手出 GPIO_BUTTON_EVT_LONG_RELEASE）
 *       松手沿：长按已触发出 GPIO_BUTTON_EVT_LONG_RELEASE，否则出 GPIO_BUTTON_EVT_CLICK
 *   事件统一由 gpio_button 任务按先后顺序送给已注册的消费者。
 *
 * 板级无关：按键表由 gpio_button_init() 的参数传入（GPIO、按下电平、名字），本组件不包含
 * 任何具体板子的键位。按键的 GPIO 中断服务（ESP_INTR_FLAG_IRAM）由本组件安装一次，
 * 其它模块的 GPIO 中断可挂在同一服务上（如 lora 的 DIO1，须在本组件初始化之后）。
 * gpio_button_init() 会自动注册一个日志观察者，把每个按键动作以 DEBUG 级别打印（tag "gpio_button"，
 * 本模块的 tag 运行期单独提到 DEBUG）；其他消费者通过 gpio_button_register_cb() 注册，
 * 排在日志观察者之后。
 */

#include <stdbool.h>
#include <stddef.h>
#include "esp_err.h"
#include "sdkconfig.h"

/* 消抖静默期(ms)与长按判定时长(ms)：默认值可在 menuconfig 的
 * "GPIO Button Configuration" 里调整（组件 Kconfig） */
#define GPIO_BUTTON_DEBOUNCE_MS CONFIG_GPIO_BUTTON_DEBOUNCE_MS
#define GPIO_BUTTON_LONG_MS CONFIG_GPIO_BUTTON_LONG_MS

/* 按键配置：GPIO 编号、按下电平、名字。name 指针被组件留存，须指向常量字符串 */
typedef struct {
    int gpio;               /* GPIO 编号 */
    bool active_low;        /* true: 按下为低（组件配上拉）；false: 按下为高（组件配下拉） */
    const char *name;
} gpio_button_config_t;

typedef enum {
    GPIO_BUTTON_EVT_PRESSED = 0,   /* 按下沿（消抖后） */
    GPIO_BUTTON_EVT_CLICK,         /* 短按：松手时未满长按时长，松手即刻触发 */
    GPIO_BUTTON_EVT_LONG,          /* 长按：按住满 GPIO_BUTTON_LONG_MS 时刻触发，不等松手 */
    GPIO_BUTTON_EVT_LONG_RELEASE,  /* 长按后的松手 */
} gpio_button_evt_t;

typedef struct {
    size_t index;          /* 按键序号（gpio_button_init 传入的表下标） */
    const char *name;      /* 按键名（配置表定义） */
    gpio_button_evt_t evt;
} gpio_button_event_t;

typedef void (*gpio_button_cb_t)(const gpio_button_event_t *evt, void *arg);

/* 初始化：逐键配置 GPIO / 中断 / 定时器，并创建 gpio_button 任务。configs 为按键表
 * （组件内部拷贝，调用方的存储可立即释放），count 为按键数（1~255）。
 * gpio_button_init() 之后 GPIO_BUTTON_STARTUP_FILTER_MS 内的事件一律丢弃 */
esp_err_t gpio_button_init(const gpio_button_config_t *configs, size_t count);

/* 注册事件消费者：回调在 gpio_button 任务上下文执行，须轻量；
 * 槽位上限 4，其中 1 个已由默认日志观察者占用 */
void gpio_button_register_cb(gpio_button_cb_t cb, void *arg);

#endif

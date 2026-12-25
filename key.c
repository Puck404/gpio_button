/*
 * 独立按键组件：边沿中断 → 消抖 → 长/短按状态机 → 事件回调。
 *
 * 流程（每个按键独立状态机）：
 *   边沿中断（每键 handler，只投 EV_EDGE 标记）
 *     → key 任务重排该键消抖定时（30ms，每边沿重置）
 *     → 消抖到期（静默期读电平，电平未变则忽略毛刺）
 *         按下沿：武装 1s 长按定时 → 出 PRESSED
 *           长按到期：出 LONG（此后松手出 LONG_RELEASE）
 *         松手沿：长按已触发出 LONG_RELEASE，否则出 CLICK（短按，即刻触发）
 *     → 事件由 key 任务串行发给消费者
 *
 * 定时器到期在 esp_timer 上下文，只向队列投标记；事件统一从 key 任务发出。
 * 板级无关：按键表由 key_init() 的参数传入；GPIO 中断服务（ESP_INTR_FLAG_IRAM）
 * 由本组件安装一次，其它模块的 GPIO 中断可挂在同一服务上（如 lora 的 DIO1，
 * 须在本组件初始化之后）。
 */

#include "key.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#include "driver/gpio.h"
#include "esp_attr.h"
#include "esp_check.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"

/* 初始化之后这段时间内的事件一律丢弃：上电时按键电平未稳定（绑带脚、上拉刚使能） */
#define KEY_STARTUP_FILTER_MS (500)
#define KEY_MAX_CONSUMERS 4
#define KEY_MAX_KEYS 255              /* 事件包里按键序号占 1 字节 */
#define KEY_QUEUE_LEN 32
#define KEY_TASK_STACK 4096
#define KEY_TASK_PRIO 3

/* ---- 每键状态 ---- */
enum { KEY_TIMER_DEBOUNCE = 0, KEY_TIMER_LONG };
typedef struct {
    bool pressed;                  /* 消抖后的逻辑按下状态 */
    bool long_fired;               /* 本次按压是否已触发长按 */
    esp_timer_handle_t timers[2];  /* [KEY_TIMER_DEBOUNCE] 消抖，[KEY_TIMER_LONG] 长按 */
} key_state_t;

/* ---- 串行化通道：中断 / 定时器到期只投递标记，状态机统一在 key 任务里跑 ---- */
enum { KEY_EV_EDGE = 0, KEY_EV_DEBOUNCED, KEY_EV_LONG };
typedef struct {
    uint8_t key_idx;
    uint8_t ev;
} key_qmsg_t;

typedef struct {
    key_cb_t cb;
    void *arg;
} key_consumer_t;

static const char *TAG = "key";
static QueueHandle_t s_event_q;
static key_config_t *s_cfg;        /* 按键表（key_init() 拷贝调用方传入的内容） */
static key_state_t *s_state;       /* 每键状态（与表平行） */
static size_t s_key_num;
static key_consumer_t s_consumers[KEY_MAX_CONSUMERS];
static size_t s_consumer_cnt;
static int64_t s_start_us;         /* key_init() 的时刻，用于开机毛刺过滤 */

/* 中断 / 定时器的 arg 打包：低 8 位按键序号，次 8 位事件类型（定时器只用序号） */
#define KEY_ARG(idx, ev)   ((void *)(uintptr_t)(((ev) << 8) | (idx)))
#define KEY_ARG_IDX(a)     ((uint8_t)((uintptr_t)(a) & 0xFF))

static bool level_pressed(const key_config_t *kcfg)
{
    return gpio_get_level((gpio_num_t)kcfg->gpio) == (kcfg->active_low ? 0 : 1);
}

static void emit(size_t idx, key_evt_t evt)
{
    key_event_t e = {
        .index = idx,
        .name = s_cfg[idx].name,
        .evt = evt,
    };
    for (size_t i = 0; i < s_consumer_cnt; i++)
    {
        s_consumers[i].cb(&e, s_consumers[i].arg);
    }
}

/* ---- 默认日志观察者：把每个按键动作打印到日志（key_init 时最先注册） ---- */
static void on_key_evt_log(const key_event_t *evt, void *arg)
{
    (void)arg;
    static const char *const names[] = {
        [KEY_EVT_PRESSED] = "原始按下",
        [KEY_EVT_CLICK] = "短按释放",
        [KEY_EVT_LONG] = "长按按下",
        [KEY_EVT_LONG_RELEASE] = "长按释放",
    };
    const size_t count = sizeof(names) / sizeof(names[0]);
    const char *n = ((size_t)evt->evt < count) ? names[evt->evt] : "?";

    ESP_LOGD(TAG, "%s %s", evt->name, n);
}

void key_register_cb(key_cb_t cb, void *arg)
{
    if (cb == NULL)
    {
        return;
    }
    if (s_consumer_cnt >= KEY_MAX_CONSUMERS)
    {
        ESP_LOGW(TAG, "消费者槽位已满，忽略注册");
        return;
    }
    s_consumers[s_consumer_cnt].cb = cb;
    s_consumers[s_consumer_cnt].arg = arg;
    s_consumer_cnt++;
}

/* ---- 定时器到期（esp_timer 上下文）：只投递标记 ---- */
static void debounce_timer_cb(void *arg)
{
    key_qmsg_t msg = { .key_idx = KEY_ARG_IDX(arg), .ev = KEY_EV_DEBOUNCED };
    xQueueSend(s_event_q, &msg, 0);
}

static void long_timer_cb(void *arg)
{
    key_qmsg_t msg = { .key_idx = KEY_ARG_IDX(arg), .ev = KEY_EV_LONG };
    xQueueSend(s_event_q, &msg, 0);
}

/* ---- GPIO 边沿中断：IRAM 保证 flash 写窗口期按键不崩；只投递标记 ---- */
static void IRAM_ATTR gpio_isr(void *arg)
{
    BaseType_t hpw = pdFALSE;
    key_qmsg_t msg = { .key_idx = KEY_ARG_IDX(arg), .ev = KEY_EV_EDGE };
    xQueueSendFromISR(s_event_q, &msg, &hpw);
    portYIELD_FROM_ISR(hpw);
}

/* ---- 状态机（key 任务上下文） ---- */

static void handle_edge(size_t idx)
{
    /* 重排消抖定时：每个边沿都重置，静默满 KEY_DEBOUNCE_MS 后才确认状态 */
    esp_timer_stop(s_state[idx].timers[KEY_TIMER_DEBOUNCE]);
    esp_timer_start_once(s_state[idx].timers[KEY_TIMER_DEBOUNCE],
                         (uint64_t)KEY_DEBOUNCE_MS * 1000ULL);
}

static void handle_debounced(size_t idx)
{
    key_state_t *st = &s_state[idx];

    /* 刚初始化的一段时间内不认事件（见 key_init 里的说明） */
    if (esp_timer_get_time() - s_start_us < (int64_t)KEY_STARTUP_FILTER_MS * 1000)
    {
        return;
    }

    bool pressed = level_pressed(&s_cfg[idx]);
    if (pressed == st->pressed)
    {
        return;     /* 消抖后电平未变化（毛刺） */
    }
    st->pressed = pressed;

    if (pressed)
    {
        st->long_fired = false;
        esp_timer_start_once(st->timers[KEY_TIMER_LONG], (uint64_t)KEY_LONG_MS * 1000ULL);
        emit(idx, KEY_EVT_PRESSED);
    }
    else
    {
        /* 松手：长按已触发出 LONG_RELEASE；否则出 CLICK（短按，即刻触发） */
        esp_timer_stop(st->timers[KEY_TIMER_LONG]);
        emit(idx, st->long_fired ? KEY_EVT_LONG_RELEASE : KEY_EVT_CLICK);
    }
}

static void handle_long(size_t idx)
{
    key_state_t *st = &s_state[idx];
    if (!st->pressed || st->long_fired)
    {
        return;     /* 松手后才到期的过期定时 */
    }
    st->long_fired = true;
    emit(idx, KEY_EVT_LONG);
}

static void key_task(void *arg)
{
    (void)arg;
    key_qmsg_t m;

    for (;;)
    {
        xQueueReceive(s_event_q, &m, portMAX_DELAY);
        switch (m.ev)
        {
        case KEY_EV_EDGE:
            handle_edge(m.key_idx);
            break;
        case KEY_EV_DEBOUNCED:
            handle_debounced(m.key_idx);
            break;
        case KEY_EV_LONG:
            handle_long(m.key_idx);
            break;
        default:
            break;
        }
    }
}

esp_err_t key_init(const key_config_t *configs, size_t count)
{
    /* 本模块的 tag 单独提到 DEBUG：全局默认级别是 INFO，而按键动作日志用 ESP_LOGD 打印。
       依赖 CONFIG_LOG_MAXIMUM_LEVEL_DEBUG（工程默认已开）：最高级别仍是 INFO 的话，
       ESP_LOGD 在编译期就被去掉，提级别也不会打印 */
    esp_log_level_set(TAG, ESP_LOG_DEBUG);

    if (configs == NULL || count == 0 || count > KEY_MAX_KEYS)
    {
        return ESP_ERR_INVALID_ARG;
    }
    if (s_cfg != NULL)
    {
        ESP_LOGW(TAG, "按键组件已初始化，忽略重复初始化");
        return ESP_OK;
    }

    /* 日志观察者最先注册：按键动作先打印，再轮到其他消费者处理 */
    key_register_cb(on_key_evt_log, NULL);

    s_event_q = xQueueCreate(KEY_QUEUE_LEN, sizeof(key_qmsg_t));
    if (s_event_q == NULL)
    {
        return ESP_ERR_NO_MEM;
    }

    if (xTaskCreate(key_task, "key", KEY_TASK_STACK, NULL, KEY_TASK_PRIO, NULL) != pdPASS)
    {
        return ESP_ERR_NO_MEM;
    }

    /* GPIO 中断服务：IRAM 标志保证 flash 写窗口期按键中断不崩 */
    esp_err_t err = gpio_install_isr_service(ESP_INTR_FLAG_IRAM);
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE)
    {
        ESP_RETURN_ON_ERROR(err, TAG, "安装 ISR 服务失败");
    }

    /* 逐键配置 GPIO（输入 + 按有效电平配上/下拉）、两个定时器、挂中断 */
    s_cfg = malloc(count * sizeof(*s_cfg));
    s_state = calloc(count, sizeof(*s_state));
    if (s_cfg == NULL || s_state == NULL)
    {
        return ESP_ERR_NO_MEM;
    }
    memcpy(s_cfg, configs, count * sizeof(*s_cfg));
    s_key_num = count;

    static const esp_timer_create_args_t timer_args[2] = {
        [KEY_TIMER_DEBOUNCE] = { .callback = debounce_timer_cb, .name = "key_deb" },
        [KEY_TIMER_LONG]     = { .callback = long_timer_cb,     .name = "key_lng" },
    };

    for (size_t i = 0; i < s_key_num; i++)
    {
        const key_config_t *kcfg = &s_cfg[i];
        key_state_t *st = &s_state[i];

        /* GPIO：输入 + 按有效电平配上/下拉；先关中断，服务装好后再设双边沿 */
        const gpio_config_t pin_cfg = {
            .pin_bit_mask = 1ULL << kcfg->gpio,
            .mode = GPIO_MODE_INPUT,
            .pull_up_en = kcfg->active_low ? GPIO_PULLUP_ENABLE : GPIO_PULLUP_DISABLE,
            .pull_down_en = kcfg->active_low ? GPIO_PULLDOWN_DISABLE : GPIO_PULLDOWN_ENABLE,
            .intr_type = GPIO_INTR_DISABLE,
        };
        ESP_RETURN_ON_ERROR(gpio_config(&pin_cfg), TAG, "GPIO[%u] 配置失败", (unsigned)i);

        for (size_t t = 0; t < 2; t++)
        {
            esp_timer_create_args_t a = timer_args[t];
            a.arg = KEY_ARG(i, 0);
            ESP_RETURN_ON_ERROR(esp_timer_create(&a, &st->timers[t]), TAG, "定时器创建失败");
        }

        /* 状态一律从"未按下"起步，上电时按住的键不报事件：内部上拉刚使能时，
           绑带脚的电平需要时间稳定，此时的"按住"不可信 */

        /* handler_add 只使能中断不设触发类型，必须显式双边沿 */
        ESP_RETURN_ON_ERROR(gpio_isr_handler_add((gpio_num_t)kcfg->gpio, gpio_isr,
                                                 KEY_ARG(i, KEY_EV_EDGE)),
                            TAG, "挂载按键中断处理器失败");
        ESP_RETURN_ON_ERROR(gpio_set_intr_type((gpio_num_t)kcfg->gpio, GPIO_INTR_ANYEDGE),
                            TAG, "设置中断触发类型失败");
    }

    s_start_us = esp_timer_get_time();
    return ESP_OK;
}

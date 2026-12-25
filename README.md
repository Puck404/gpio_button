# gpio_button

GPIO 按键组件 for ESP-IDF：边沿中断 → 消抖 → 长/短按状态机 → 事件回调。
板级无关：按键表（GPIO、按下电平、键名）由 `gpio_button_init()` 的参数传入，
组件不含任何具体板子的键位。

## 特性

- **边沿中断驱动**：不轮询。每个边沿重排该键的消抖定时，静默满 `GPIO_BUTTON_DEBOUNCE_MS`
  后读电平确认，电平未变视为毛刺丢弃；
- **短按即刻触发**（松手时未满长按时长）、**长按到期即触发**（不等松手，此后松手出
  LONG_RELEASE 事件）；
- **启动毛刺过滤**：初始化后 `GPIO_BUTTON_STARTUP_FILTER_MS` 内的事件一律丢弃
  （上电时绑带脚、内部上拉刚使能，电平未稳定）；
- **IRAM 中断服务**：flash 写窗口期（如写 NVS/split 分区）按键中断不会崩；
  其它模块的 GPIO 中断可挂同一服务（如 LoRa 模组的 DIO1，须在本组件初始化之后）；
- 事件统一由组件任务按序分发给消费者，最多 4 个槽位（自带一个日志观察者占 1 个，
  把每个按键动作以 DEBUG 级别打印，tag `gpio_button`）；
- 最多 255 个按键；行为参数（消抖/长按/启动过滤）经 Kconfig 可调。

## 用法

在工程的 `idf_component.yml` 里：

```yaml
dependencies:
  gpio_button:
    git: "https://github.com/Puck404/gpio_button.git"
    version: "v0.2.0"
```

板级键位表建议放在 main 侧（枚举与表同文件相邻，界面按下标映射）：

```c
#include "gpio_button.h"

typedef enum { BTN_POWER = 0, BTN_PAIR, BTN_COUNT } btn_id_t;

static const gpio_button_config_t s_keys[BTN_COUNT] = {
    [BTN_POWER] = { .gpio = 2, .active_low = true, .name = "POWER" },
    [BTN_PAIR]  = { .gpio = 0, .active_low = true, .name = "PAIR"  },
};

/* 回调在组件任务上下文执行，须轻量 */
static void on_key(const gpio_button_event_t *evt, void *arg)
{
    if (evt->evt == GPIO_BUTTON_EVT_CLICK && evt->index == BTN_PAIR) {
        /* ... */
    }
}

void app_init_keys(void)
{
    ESP_ERROR_CHECK(gpio_button_init(s_keys, BTN_COUNT));
    gpio_button_register_cb(on_key, NULL);
}
```

## Kconfig

| 选项 | 默认 | 说明 |
|------|------|------|
| `GPIO_BUTTON_DEBOUNCE_MS` | 30 | 边沿后电平保持稳定满此时长才确认状态，每个边沿都重置 |
| `GPIO_BUTTON_LONG_MS` | 1000 | 按住满此时长触发 LONG 事件，不等松手 |
| `GPIO_BUTTON_STARTUP_FILTER_MS` | 500 | 初始化后这段时间内的按键事件一律丢弃 |

## License

Apache-2.0（见 [LICENSE](LICENSE)）。

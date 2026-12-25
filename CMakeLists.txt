# 独立按键组件：边沿中断 → 消抖 → 长/短按状态机 → 事件回调。
# 板级无关：按键表由 gpio_button_init() 的参数传入（板级键位在使用方，如 main/gpio_button/gpio_button_board.h）。
# GPIO 中断服务（IRAM）由本组件安装，其它模块（如 lora 的 DIO1）可挂同一服务。
idf_component_register(SRCS "gpio_button.c"
                       INCLUDE_DIRS "."
                       PRIV_REQUIRES esp_driver_gpio esp_timer)

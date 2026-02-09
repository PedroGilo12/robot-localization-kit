#include "device_status.h"

#include <zephyr/kernel.h>
#include <zephyr/drivers/gpio.h>

#define DEVICE_STATUS_LED DT_ALIAS(led0)

#define DEVICE_STATUS_0_HZ 0
#define DEVICE_STATUS_1_HZ 1000
#define DEVICE_STATUS_5_HZ 200

static struct device_status {
    enum dev_status status;
    const struct gpio_dt_spec led;
    uint16_t periods[_STATUS_AMOUNT];
} self = {
    .status = STATUS_DISCONNECTED,
    .led = GPIO_DT_SPEC_GET(DEVICE_STATUS_LED, gpios),
    .periods = {
        [STATUS_DISCONNECTED] = DEVICE_STATUS_1_HZ,
        [STATUS_ONLY_CONNECTED] = DEVICE_STATUS_5_HZ,
        [STATUS_CONNECTED_TO_ROS_AGENT] = DEVICE_STATUS_0_HZ,
    }
};

static void device_status_work_handler(struct k_work *work);
K_WORK_DEFINE(device_status_work, device_status_work_handler);

static void device_status_timer_handler(struct k_timer *dummy);
K_TIMER_DEFINE(device_status_timer, device_status_timer_handler, NULL);

static void device_status_timer_handler(struct k_timer *dummy)
{
    k_work_submit(&device_status_work);
}

static void device_status_work_handler(struct k_work *work)
{
    gpio_pin_toggle_dt(&self.led);
}

int device_status_init(void) {
    if (!gpio_is_ready_dt(&self.led)) {
        return -1;
    }

    gpio_pin_configure_dt(&self.led, GPIO_OUTPUT_ACTIVE);

    device_status_set(STATUS_DISCONNECTED);
    return 0;
}

void device_status_set(enum dev_status status) {
    if(status >= _STATUS_AMOUNT) {
        return;
    }

    uint16_t period_ms = self.periods[status];

    self.status = status;

    if(period_ms == DEVICE_STATUS_0_HZ) {
        k_timer_stop(&device_status_timer);
        gpio_pin_set_dt(&self.led, 1);
        return;
    }

    k_timer_start(&device_status_timer, K_MSEC(period_ms), K_MSEC(period_ms));
}
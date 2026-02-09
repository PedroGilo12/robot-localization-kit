#ifndef ZBUS_CHAN_H
#define ZBUS_CHAN_H

#include <zephyr/zbus/zbus.h>

struct zchan_sensor_data_msg {
    float accel[3];
    float gyro[3];
    float mag[3];
};

ZBUS_CHAN_DECLARE(app_fsm_evt_chan);
ZBUS_CHAN_DECLARE(sensor_data_chan);
ZBUS_CHAN_DECLARE(wifi_status_chan);

#endif /* ZBUS_CHAN_H */
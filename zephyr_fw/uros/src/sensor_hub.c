#include "sensor_hub.h"

#include <stdio.h>
#include <zephyr/device.h>
#include <zephyr/logging/log.h>
#include <zephyr/kernel.h>
#include <zephyr/drivers/sensor.h>
#include "app_fsm.h"

#include "zbus_chan.h"

#define SENSOR_HUB_STACK_SIZE 4096
#define SENSOR_HUB_PRIORITY 5

LOG_MODULE_REGISTER(sensor_hub, LOG_LEVEL_DBG);

static struct sensor_hub {
    struct device *mpu6050;
    struct device *hmc5883l;
} self = {
    .mpu6050 = NULL,
    .hmc5883l = NULL,
};

static void sensor_hub_thread(void *, void *, void *);

K_THREAD_DEFINE(sensor_hub_tid, SENSOR_HUB_STACK_SIZE,
                sensor_hub_thread, NULL, NULL, NULL,
                SENSOR_HUB_PRIORITY, 0, 0);

ZBUS_CHAN_DEFINE(sensor_data_chan,       
                 struct zchan_sensor_data_msg,
                 NULL,                   
                 NULL,                   
                 ZBUS_OBSERVERS_EMPTY,   
                 ZBUS_MSG_INIT(0)        
);

static int sensor_hub_process(struct zchan_sensor_data_msg *out)
{
	struct sensor_value accel[3], gyro[3], mag[3];

	int rc = sensor_sample_fetch(self.mpu6050);

	if (rc == 0) {
		rc = sensor_channel_get(self.mpu6050, SENSOR_CHAN_ACCEL_XYZ, accel);
	}
	if (rc == 0) {
		rc = sensor_channel_get(self.mpu6050, SENSOR_CHAN_GYRO_XYZ, gyro);
	}

	if (rc == 0) {
		for (int i = 0; i < 3; i++) {
			out->accel[i] = (float)sensor_value_to_double(&accel[i]);
			out->gyro[i]  = (float)sensor_value_to_double(&gyro[i]);
		}
	}

	rc = sensor_sample_fetch(self.hmc5883l);
	if (rc == 0) {
		rc = sensor_channel_get(self.hmc5883l, SENSOR_CHAN_MAGN_XYZ, mag);
	}
	if (rc == 0) {
		for (int i = 0; i < 3; i++) {
			out->mag[i] = (float)sensor_value_to_double(&mag[i]);
		}
	}

	return rc;
}

static void sensor_hub_thread(void *, void *, void *) {
    LOG_INF("Sensor hub thread started...");
    
    int err = 0;
    struct zchan_sensor_data_msg msg = {0};
    struct app_fsm_evt_data evt = {0};
    evt.id = APP_FSM_ROS_TICK;
    
    while (true) {
        
        sensor_hub_process(&msg);

        err = zbus_chan_pub(&sensor_data_chan, &msg, K_MSEC(200));
        if (err) {
            LOG_ERR("Falha ao publicar no ZBus: %d", err);
        }

        evt.data.sensor_data = msg;
        err = zbus_chan_pub(&app_fsm_evt_chan, &evt, K_MSEC(200));
        if (err) {
            LOG_ERR("Falha ao publicar no ZBus: %d", err);
        }

        k_sleep(K_MSEC(10));
    }
}

int sensor_hub_init(void) {

    self.mpu6050 = DEVICE_DT_GET_ANY(invensense_mpu6050);
	if (!device_is_ready(self.mpu6050)) {
		LOG_ERR("Device %s is not ready", self.mpu6050->name);
		return -1;
	}
    LOG_INF("Device %s ready", self.mpu6050->name);

    self.hmc5883l = DEVICE_DT_GET_ANY(honeywell_hmc5883l);
	if (!device_is_ready(self.hmc5883l)) {
		LOG_ERR("Device %s is not ready", self.hmc5883l->name);
		return -1;
	}
    LOG_INF("Device %s ready", self.hmc5883l->name);

    return 0;
}
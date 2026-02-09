#include "uros_node.h"

#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <std_msgs/msg/int32.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <rmw_microros/rmw_microros.h>
#include <microros_transports.h>
#include <zephyr/logging/log.h>

#include "app_fsm.h"
#include "zbus_chan.h"

#define UROS_NODE_NAME "robot_localization_kit"
#define UROS_NODE_SHORT_NAME "rlk"
#define UROS_NODE_IMU_PUBLISHER_NAME UROS_NODE_SHORT_NAME "/imu/raw"

LOG_MODULE_REGISTER(uros_node, LOG_LEVEL_DBG);

static struct uros_node {
    rcl_publisher_t imu_raw_publisher;
    rclc_support_t support;
    rcl_node_t node;
    rcl_allocator_t allocator;
    zephyr_transport_params_t default_params;
} self = {
    .imu_raw_publisher = {0},
    .support = {0},
    .node = {0},
    .allocator = {0},
    .default_params = {{0,0,0}, CONFIG_UROS_AGENT_IP, CONFIG_UROS_AGENT_PORT},
};

int uros_node_init(void) {
    int err = 0;
    rcl_ret_t rcl_err = RMW_RET_OK;
    struct app_fsm_evt_data evt = {0};

    rmw_uros_set_custom_transport(
        false,
        (void *)&self.default_params,
        zephyr_transport_open,
        zephyr_transport_close,
        zephyr_transport_write,
        zephyr_transport_read
    );

    self.allocator = rcl_get_default_allocator();

    do {
        LOG_INF("Trying to connect to ros agent.");
        rcl_err = rclc_support_init(&self.support, 0, NULL, &self.allocator);
        k_sleep(K_MSEC(1000));
    } while(rcl_err != RCL_RET_OK);

    LOG_INF("Sucess to connect to ros agent.");

    rcl_err = rclc_node_init_default(&self.node, UROS_NODE_NAME, "", &self.support);
    if((rcl_err != RCL_RET_OK)){
        LOG_ERR("Failed status on line %d: %d. Aborting.\n",__LINE__,(int)rcl_err);
        return -1;
    }

    evt.id = APP_FSM_EVENT_CONNECTED_TO_ROS_AGENT;
    err = zbus_chan_pub(&app_fsm_evt_chan, &evt, K_MSEC(100));
    if (err) {
        LOG_ERR("Falha ao publicar no ZBus: %d", err);
    }

    return 0;
}

int uros_node_up_publishers(void) {
    rcl_ret_t rcl_err = RMW_RET_OK;

    rcl_err = rclc_publisher_init_default(
        &self.imu_raw_publisher,
        &self.node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, Imu),
        UROS_NODE_IMU_PUBLISHER_NAME);
    
    if (rcl_err != RCL_RET_OK)
    {
        LOG_ERR("Failed status on line %d: %d. Aborting.\n",__LINE__,(int)rcl_err);
        return -1;
    }   

    LOG_INF("Success to create publishers.");

    return 0;
}


#include "app_fsm.h"

#include <zephyr/kernel.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/smf.h>
#include <zephyr/logging/log.h>

#include "device_status.h"
#include "uros_node.h"
#include "wifi_manager.h"

#define APP_FSM_STACK_SIZE 4096
#define APP_FSM_PRIORITY 5

LOG_MODULE_REGISTER(app_fsm_module, LOG_LEVEL_DBG);

enum app_fsm_state {
    APP_FSM_STATE_DISCONNECTED,
    APP_FSM_STATE_CONNECTED,
    APP_FSM_SATE_ROS_RUNNING,
};

struct app_fsm_obj {
    struct smf_ctx ctx;
    struct app_fsm_evt_data evt;
} s_obj;

static void app_fsm_state_disconnected_entry(void *o);
static enum smf_state_result app_fsm_state_disconnected_run(void * o);

static void app_fsm_state_connected_entry(void *o);
static enum smf_state_result app_fsm_state_connected_run(void * o);

static void app_fsm_state_ros_running_entry(void *o);
static enum smf_state_result app_fsm_state_ros_running_run(void * o);

static const struct smf_state demo_states[] = {
        [APP_FSM_STATE_DISCONNECTED] = SMF_CREATE_STATE(app_fsm_state_disconnected_entry, app_fsm_state_disconnected_run, NULL, NULL, NULL),
        [APP_FSM_STATE_CONNECTED] = SMF_CREATE_STATE(app_fsm_state_connected_entry, app_fsm_state_connected_run, NULL, NULL, NULL),
        [APP_FSM_SATE_ROS_RUNNING] = SMF_CREATE_STATE(app_fsm_state_ros_running_entry, app_fsm_state_ros_running_run, NULL, NULL, NULL),
};

static void app_fsm_state_disconnected_entry(void *o) {
    LOG_DBG("Entry in disconnected state");
    device_status_set(STATUS_DISCONNECTED);
}

static enum smf_state_result app_fsm_state_disconnected_run(void * o) {
    struct app_fsm_obj *s = (struct app_fsm_obj *)o;

    switch(s->evt.id) {
        case APP_FSM_EVENT_CONNECT: {
            LOG_INF("Connected!");
            smf_set_state(SMF_CTX(&s_obj), &demo_states[APP_FSM_STATE_CONNECTED]);
            break;
        }
        default: {
            /* DO NOTHING */
            break;
        }
    }

    return SMF_EVENT_HANDLED;
}

static void app_fsm_state_connected_entry(void *o) {    
    LOG_DBG("Entry in connected state");
    device_status_set(STATUS_ONLY_CONNECTED);
    uros_node_init();
}

static enum smf_state_result app_fsm_state_connected_run(void * o) {
    struct app_fsm_obj *s = (struct app_fsm_obj *)o;

    switch(s->evt.id) {
        case APP_FSM_EVENT_DISCONNECT: {
            LOG_INF("Disconnected!");
            smf_set_state(SMF_CTX(&s_obj), &demo_states[APP_FSM_STATE_DISCONNECTED]);
            break;
        }
        case APP_FSM_EVENT_CONNECTED_TO_ROS_AGENT: {
            LOG_INF("Connected to Agent!");
            smf_set_state(SMF_CTX(&s_obj), &demo_states[APP_FSM_SATE_ROS_RUNNING]);
            break;
        }
        default: {
            /* DO NOTHING */
            break;
        }
    }

    return SMF_EVENT_HANDLED;
}

static void app_fsm_state_ros_running_entry(void *o) {
    LOG_DBG("Entry in ros running state");
    device_status_set(STATUS_CONNECTED_TO_ROS_AGENT);
    uros_node_up_publishers();
}

static enum smf_state_result app_fsm_state_ros_running_run(void * o) {
    struct app_fsm_obj *s = (struct app_fsm_obj *)o;

    switch(s->evt.id) {
        case APP_FSM_EVENT_DISCONNECT: {
            LOG_INF("Disconnected into app_fsm_state_ros_running_run!");
            smf_set_state(SMF_CTX(&s_obj), &demo_states[APP_FSM_STATE_DISCONNECTED]);
            break;
        }
        case APP_FSM_ROS_TICK:{
            uros_node_publish_imu(s->evt.data.sensor_data.accel,
                                  s->evt.data.sensor_data.gyro,
                                  s->evt.data.sensor_data.mag);
            break;
        }
        default: {
            /* DO NOTHING */
            break;
        }
    }

    return SMF_EVENT_HANDLED;
};

ZBUS_SUBSCRIBER_DEFINE(app_fsm_subscriber, 16);

ZBUS_CHAN_DEFINE(app_fsm_evt_chan,       
                 struct app_fsm_evt_data,
                 NULL,                   
                 NULL,                   
                 ZBUS_OBSERVERS(app_fsm_subscriber),   
                 ZBUS_MSG_INIT(0)        
);

static void app_fsm_thread(void *, void *, void *) {
    const struct zbus_channel *chan;

    smf_set_initial(SMF_CTX(&s_obj), &demo_states[APP_FSM_STATE_DISCONNECTED]);

    while (!zbus_sub_wait(&app_fsm_subscriber, &chan, K_FOREVER)) {
            struct app_fsm_evt_data evt = {0};

            if (&app_fsm_evt_chan == chan) {
                    zbus_chan_read(&app_fsm_evt_chan, &evt, K_NO_WAIT);
                    s_obj.evt = evt;
                    
                    smf_run_state(SMF_CTX(&s_obj));
            }
    }
}

K_THREAD_DEFINE(app_fsm_tid, APP_FSM_STACK_SIZE,
                app_fsm_thread, NULL, NULL, NULL,
                APP_FSM_PRIORITY, 0, 0);


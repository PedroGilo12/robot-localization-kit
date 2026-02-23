#ifndef APP_FSM_H
#define APP_FSM_H

#include "zbus_chan.h"

enum app_fsm_event {
    APP_FSM_EVENT_DEFAULT = 0,
    APP_FSM_EVENT_DISCONNECT,
    APP_FSM_EVENT_CONNECT,
    APP_FSM_EVENT_CONNECTED_TO_ROS_AGENT,
    APP_FSM_ROS_TICK,
};

struct app_fsm_evt_data {
    enum app_fsm_event id;

    union data {
        struct zchan_sensor_data_msg sensor_data;
    } data;
};

#endif /* APP_FSM_H */
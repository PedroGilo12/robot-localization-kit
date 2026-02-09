#ifndef DEVICE_STATUS_H
#define DEVICE_STATUS_H

enum dev_status {
    STATUS_DISCONNECTED = 0,
    STATUS_ONLY_CONNECTED,
    STATUS_CONNECTED_TO_ROS_AGENT,
    _STATUS_AMOUNT,
};

int device_status_init(void);
void device_status_set(enum dev_status status);
enum dev_status device_status_get(void);

#endif /* DEVICE_STATUS_H */
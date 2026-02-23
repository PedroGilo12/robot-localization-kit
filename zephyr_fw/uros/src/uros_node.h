#ifndef UROS_NODE_H
#define UROS_NODE_H

int uros_node_init(void);
int uros_node_fini(void);
int uros_node_up_publishers(void);
int uros_node_publish_imu(float accel[3], float gyro[3], float mag[3]);

#endif /* UROS_NODE_H */
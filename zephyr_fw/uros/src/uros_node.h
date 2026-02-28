#ifndef UROS_NODE_H
#define UROS_NODE_H

typedef enum {
    IMU_ORIENTATION_STATIC = 0,
    IMU_ORIENTATION_MADGWICK,
    IMU_ORIENTATION_COUNT
} imu_orientation_method_t;

int uros_node_init(void);
int uros_node_fini(void);
int uros_node_up_publishers(void);
int uros_node_publish_imu(float accel[3], float gyro[3], float mag[3]);

int uros_node_set_orientation_method(imu_orientation_method_t method);

#endif /* UROS_NODE_H */
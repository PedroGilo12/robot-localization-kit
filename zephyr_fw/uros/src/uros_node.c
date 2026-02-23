#include "uros_node.h"

#include <zephyr/kernel.h>
#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <sensor_msgs/msg/imu.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <rmw_microros/rmw_microros.h>
#include <microros_transports.h>
#include <zephyr/logging/log.h>

#include "app_fsm.h"
#include "uros_allocator.h"
#include "zbus_chan.h"

#include <math.h>

#define UROS_NODE_NAME "robot_localization_kit"
#define UROS_NODE_SHORT_NAME "rlk"
#define UROS_NODE_IMU_PUBLISHER_NAME UROS_NODE_SHORT_NAME "/imu/raw"
#define UROS_NODE_IMU_FRAME_ID "imu_link"
#define UROS_NODE_STACK_SIZE 4096
#define UROS_NODE_PRIORITY 5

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

K_SEM_DEFINE(uros_init_sem, 0, 1);

static void uros_node_thread(void *, void *, void *) {
    int err = 0;
    rcl_ret_t rcl_err = RMW_RET_OK;
    struct app_fsm_evt_data evt = {0};

    k_sem_take(&uros_init_sem, K_FOREVER);

    rmw_uros_set_custom_transport(
        false,
        (void *)&self.default_params,
        zephyr_transport_open,
        zephyr_transport_close,
        zephyr_transport_write,
        zephyr_transport_read
    );

    self.allocator = uros_get_psram_allocator();

    do {
        LOG_INF("Trying to connect to ros agent.");
        rcl_err = rclc_support_init(&self.support, 0, NULL, &self.allocator);
        if (rcl_err != RCL_RET_OK) {
            rclc_support_fini(&self.support);
            k_sleep(K_MSEC(1000));
        }
    } while(rcl_err != RCL_RET_OK);

    LOG_INF("Sucess to connect to ros agent.");

    rcl_err = rclc_node_init_default(&self.node, UROS_NODE_NAME, "", &self.support);
    if (rcl_err != RCL_RET_OK) {
        LOG_ERR("Failed status on line %d: %d. Aborting.\n", __LINE__, (int)rcl_err);
        return;
    }

    evt.id = APP_FSM_EVENT_CONNECTED_TO_ROS_AGENT;
    err = zbus_chan_pub(&app_fsm_evt_chan, &evt, K_MSEC(100));
    if (err) {
        LOG_ERR("Falha ao publicar no ZBus: %d", err);
    }
}

K_THREAD_DEFINE(uros_node_tid, UROS_NODE_STACK_SIZE,
                uros_node_thread, NULL, NULL, NULL,
                UROS_NODE_PRIORITY, 0, 0);

int uros_node_init(void) {
    k_sem_give(&uros_init_sem);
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

static void accel_mag_to_quaternion(const float accel[3], const float mag[3],
                                    double *qw, double *qx,
                                    double *qy, double *qz)
{
    float ax = accel[0], ay = accel[1], az = accel[2];
    float mx = mag[0],   my = mag[1],   mz = mag[2];

    /* Roll e pitch a partir da gravidade */
    float roll  = atan2f(ay, az);
    float pitch = atan2f(-ax, sqrtf(ay * ay + az * az));

    /* Magnetômetro com compensação de inclinação */
    float cr = cosf(roll),  sr = sinf(roll);
    float cp = cosf(pitch), sp = sinf(pitch);

    /* Projeção no plano horizontal via R = Ry(pitch)·Rx(roll):
     * Bx_h = mx·cos(p) + my·sin(p)·sin(r) + mz·sin(p)·cos(r)
     * By_h = my·cos(r) − mz·sin(r)
     */
    float mx2 = mx * cp + my * sp * sr + mz * sp * cr;
    float my2 = my * cr - mz * sr;
    float yaw  = atan2f(-my2, mx2);

    /* Euler (roll, pitch, yaw) → quaternion — convenção ZYX */
    float cr2 = cosf(roll  / 2.0f), sr2 = sinf(roll  / 2.0f);
    float cp2 = cosf(pitch / 2.0f), sp2 = sinf(pitch / 2.0f);
    float cy2 = cosf(yaw   / 2.0f), sy2 = sinf(yaw   / 2.0f);

    *qw = (double)(cr2 * cp2 * cy2 + sr2 * sp2 * sy2);
    *qx = (double)(sr2 * cp2 * cy2 - cr2 * sp2 * sy2);
    *qy = (double)(cr2 * sp2 * cy2 + sr2 * cp2 * sy2);
    *qz = (double)(cr2 * cp2 * sy2 - sr2 * sp2 * cy2);
}

int uros_node_publish_imu(float accel[3], float gyro[3], float mag[3]) {
    sensor_msgs__msg__Imu imu_msg = {0};

    int64_t time_ns = rmw_uros_epoch_nanos();
    imu_msg.header.stamp.sec     = (int32_t)(time_ns / 1000000000LL);
    imu_msg.header.stamp.nanosec = (uint32_t)(time_ns % 1000000000LL);

    static char frame_id[] = UROS_NODE_IMU_FRAME_ID;
    imu_msg.header.frame_id.data     = frame_id;
    imu_msg.header.frame_id.size     = sizeof(UROS_NODE_IMU_FRAME_ID) - 1;
    imu_msg.header.frame_id.capacity = sizeof(frame_id);

    /* O acelerômetro entrega força específica (reação ao chão = +Z em repouso).
     * Negamos para obter o vetor gravitacional apontando para baixo (-Z em repouso).
     * ATENÇÃO: se usar robot_localization com REP-145, remova a negação e ajuste
     * a configuração do nó para que ele subtraia a gravidade internamente.
     */
    imu_msg.linear_acceleration.x = -accel[0];
    imu_msg.linear_acceleration.y = -accel[1];
    imu_msg.linear_acceleration.z = -accel[2];

    imu_msg.angular_velocity.x = gyro[0];
    imu_msg.angular_velocity.y = gyro[1];
    imu_msg.angular_velocity.z = gyro[2];

    double qw, qx, qy, qz;
    accel_mag_to_quaternion(accel, mag, &qw, &qx, &qy, &qz);
    imu_msg.orientation.w = qw;
    imu_msg.orientation.x = qx;
    imu_msg.orientation.y = qy;
    imu_msg.orientation.z = qz;

    imu_msg.orientation_covariance[0] = 0.1;
    imu_msg.orientation_covariance[4] = 0.1;
    imu_msg.orientation_covariance[8] = 0.1;

    imu_msg.linear_acceleration_covariance[0] = -1.0;
    imu_msg.angular_velocity_covariance[0]    = -1.0;

    rcl_ret_t rcl_err = rcl_publish(&self.imu_raw_publisher, &imu_msg, NULL);
    if (rcl_err != RCL_RET_OK) {
        LOG_ERR("Failed to publish IMU: %d", (int)rcl_err);
        return -1;
    }

    return 0;
}


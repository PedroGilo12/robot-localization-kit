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

#include <zsl/zsl.h>
#include <zsl/orientation/orientation.h>
#include <zsl/instrumentation.h>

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

#define UROS_NODE_IMU_SAMPLE_RATE_HZ 100U

LOG_MODULE_REGISTER(uros_node, LOG_LEVEL_DBG);

static struct zsl_fus_madg_cfg madg_cfg = {
	.beta = 0.174,
};

static struct zsl_fus_drv madgwick_drv = {
	.init_handler = zsl_fus_madg_init,
	.feed_handler = zsl_fus_madg_feed,
	.error_handler = zsl_fus_madg_error,
	.config = &madg_cfg,
};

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

static struct {
    imu_orientation_method_t method;
    bool madg_ready;
    struct zsl_quat madg_q;
} orient_state = {
    .method     = IMU_ORIENTATION_MADGWICK,
    .madg_ready = false,
    .madg_q     = { .r = 1.0f, .i = 0.0f, .j = 0.0f, .k = 0.0f },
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

    int fus_err = madgwick_drv.init_handler(UROS_NODE_IMU_SAMPLE_RATE_HZ,
                                             madgwick_drv.config);
    if (fus_err) {
        LOG_WRN("Madgwick init failed: %d", fus_err);
    } else {
        orient_state.madg_q = (struct zsl_quat){ .r = 1.0f, .i = 0.0f,
                                                  .j = 0.0f, .k = 0.0f };
        orient_state.madg_ready = true;
        LOG_INF("Madgwick filter ready at %u Hz.", UROS_NODE_IMU_SAMPLE_RATE_HZ);
    }

    return 0;
}

static void accel_mag_to_quaternion(const float accel[3], const float mag[3],
                                    double *qw, double *qx,
                                    double *qy, double *qz)
{
    float ax = accel[0], ay = accel[1], az = accel[2];
    float mx = mag[0],   my = mag[1],   mz = mag[2];

    float roll  = atan2f(ay, az);
    float pitch = atan2f(-ax, sqrtf(ay * ay + az * az));

    float cr = cosf(roll),  sr = sinf(roll);
    float cp = cosf(pitch), sp = sinf(pitch);

    float mx2 = mx * cp + my * sp * sr + mz * sp * cr;
    float my2 = my * cr - mz * sr;
    float yaw  = atan2f(-my2, mx2);

    float cr2 = cosf(roll  / 2.0f), sr2 = sinf(roll  / 2.0f);
    float cp2 = cosf(pitch / 2.0f), sp2 = sinf(pitch / 2.0f);
    float cy2 = cosf(yaw   / 2.0f), sy2 = sinf(yaw   / 2.0f);

    *qw = (double)(cr2 * cp2 * cy2 + sr2 * sp2 * sy2);
    *qx = (double)(sr2 * cp2 * cy2 - cr2 * sp2 * sy2);
    *qy = (double)(cr2 * sp2 * cy2 + sr2 * cp2 * sy2);
    *qz = (double)(cr2 * cp2 * sy2 - sr2 * sp2 * cy2);
}

static void accel_mag_to_quaternion_madg(const float accel[3],
                                         const float gyro[3],
                                         const float mag[3],
                                         double *qw, double *qx,
                                         double *qy, double *qz)
{
    zsl_real_t a_data[3] = { accel[0], accel[1], accel[2] };
    zsl_real_t g_data[3] = { gyro[0],  gyro[1],  gyro[2]  };
    zsl_real_t m_data[3] = { mag[0],   mag[1],   mag[2]   };

    struct zsl_vec a_vec = { .sz = 3, .data = a_data };
    struct zsl_vec g_vec = { .sz = 3, .data = g_data };
    struct zsl_vec m_vec = { .sz = 3, .data = m_data };

    int err = madgwick_drv.feed_handler(&a_vec, NULL, &g_vec, NULL,
                                        &orient_state.madg_q,
                                        madgwick_drv.config);
    if (err) {
        LOG_WRN("Madgwick feed failed: %d", err);
        return;
    }

    *qw = (double)orient_state.madg_q.r;
    *qx = (double)orient_state.madg_q.i;
    *qy = (double)orient_state.madg_q.j;
    *qz = (double)orient_state.madg_q.k;
}

int uros_node_set_orientation_method(imu_orientation_method_t method)
{
    if (method >= IMU_ORIENTATION_COUNT) {
        return -EINVAL;
    }
    orient_state.method = method;
    LOG_INF("Orientation method: %d", (int)method);
    return 0;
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

    imu_msg.linear_acceleration.x = accel[0];
    imu_msg.linear_acceleration.y = accel[1];
    imu_msg.linear_acceleration.z = accel[2];

    imu_msg.angular_velocity.x = gyro[0];
    imu_msg.angular_velocity.y = gyro[1];
    imu_msg.angular_velocity.z = gyro[2];

    double qw = 1.0, qx = 0.0, qy = 0.0, qz = 0.0;

    switch (orient_state.method) {
    case IMU_ORIENTATION_MADGWICK:
        if (orient_state.madg_ready) {
            accel_mag_to_quaternion_madg(accel, gyro, mag, &qw, &qx, &qy, &qz);
            break;
        }
        __fallthrough;
    case IMU_ORIENTATION_STATIC:
    default:
        accel_mag_to_quaternion(accel, mag, &qw, &qx, &qy, &qz);
        break;
    }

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


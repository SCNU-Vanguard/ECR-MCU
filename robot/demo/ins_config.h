#ifndef INS_CONFIG_H__
#define INS_CONFIG_H__
#include "cdd/imu/ins/ins.h"

/* INS_IMU 选择姿态来源；各驱动配置在被选中或对应 CONFIG_* 启用时提供。 */
#define INS_ALGORITHM                       AHRS_ALGORITHM_MEKF
#define INS_IMU                             INS_IMU_DML1



/* 1：静止台架学习零偏。上车前改为 0。 */
#define INS_ASSUME_STATIONARY               1U

#if INS_IMU == INS_IMU_BMI088 || defined(CONFIG_CDD_IMU_BMI088)//如果去掉会bmi088.c会编译报错
/* BMI088 驱动编译时需要标定表。X/Y/Z：加速度 scale、加速度 offset（m/s²）、陀螺 offset（rad/s）。45.352587 °C 标定。 */
#define BMI088_CALIBRATION_TABLE(X) \
    X(1.0082575754f, -0.0773002426f,  0.004310322192f) \
    X(1.0059449421f,  0.0056996940f, -0.007818833371f) \
    X(1.0075691343f,  0.0187196156f,  0.001523378717f)

/* PB1 / TIM3_CH4，10 Hz。打开 CONFIG_CDD_IMU_BMI088_HEATER 才生效。TPU 全包外壳把 MAX_DUTY 改为 0.01，并降低积分上限。 */
#define BMI088_HEATER_TARGET_C              45.0f
#define BMI088_HEATER_SHUTDOWN_C            50.0f
#define BMI088_HEATER_PREHEAT_DUTY          0.25f
#define BMI088_HEATER_PREHEAT_MARGIN_C      5.0f
#define BMI088_HEATER_KP                    0.05f       /* 占空比 / °C */
#define BMI088_HEATER_KI                    0.1f        /* 每个调用周期累加 */
#define BMI088_HEATER_KD                    0.0f
#define BMI088_HEATER_INTEGRAL_LIMIT        0.02f
#define BMI088_HEATER_INTEGRAL_PRESET       0.01f       /* 不超过 INTEGRAL_LIMIT */
#define BMI088_HEATER_MAX_DUTY              0.02f
#define BMI088_HEATER_DEAD_BAND_C           0.0f

_Static_assert(BMI088_HEATER_INTEGRAL_PRESET <= BMI088_HEATER_INTEGRAL_LIMIT,
               "BMI088_HEATER_INTEGRAL_PRESET must not exceed BMI088_HEATER_INTEGRAL_LIMIT");

#endif

#if INS_IMU == INS_IMU_HI05R3 || defined(CONFIG_CDD_IMU_HI05R3)

/* CAN_BUS1/2/3 = FDCAN1/2/3。周期 1000000/HI05R3_RATE_HZ 微秒，并打开加速度、角速度、四元数。
 * HI05R3_ATTITUDE_AHRS 用 INS_ALGORITHM，HI05R3_ATTITUDE_DEVICE 用模块四元数。 */
#define HI05R3_BUS                          CAN_BUS1
#define HI05R3_NODE_ID                      0x0Fu
#define HI05R3_RATE_HZ                      200u
#define HI05R3_ATTITUDE                     HI05R3_ATTITUDE_DEVICE

#endif

#if INS_IMU == INS_IMU_DML1 || defined(CONFIG_CDD_IMU_DML1)
/* 通信模式须与设备一致。应答模式按所选报文类型轮询。 */
#define DML1_MODE                       DML1_MODE_CAN_REQUEST
#define DML1_REQUEST_FREQ_HZ            OS_FREQ_1000HZ       /* 应答模式的总请求频率(实际频率要除以所需的数据类型数) */
#define DML1_CAN_BUS                    CAN_BUS2            /* CAN 模式使用 */
#define DML1_RS485_UART                 UART_RS485_SENSOR   /* RS485 模式使用 */
#define DML1_RX_TIMEOUT                 OS_TIMEOUT_50MS     /* 掉线超时，使用非零 OS_TIMEOUT_* 档位*/
#define DML1_REQUEST_TYPES              (DML1_DATA_QUATERNION | DML1_DATA_EULER | DML1_DATA_ACCEL | DML1_DATA_GYRO) //仅应答模式设置有效
#define DML1_SLAVE_ID                   0x01u  /* CAN 命令 ID 和 RS485 从机地址（RS485使用低8位） */
#define DML1_CAN_MST_ID                 0x11u  

#endif

#if INS_IMU != INS_IMU_BMI088 && INS_IMU != INS_IMU_HI05R3 && INS_IMU != INS_IMU_DML1
#error "INS_IMU must be INS_IMU_BMI088, INS_IMU_HI05R3, or INS_IMU_DML1"
#endif
#endif

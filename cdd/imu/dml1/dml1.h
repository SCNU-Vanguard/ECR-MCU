#ifndef __DML1_H__
#define __DML1_H__
#include "component/common/types.h"

typedef struct
{
    uint8_t id;
    float accel[3];
    float angular[3];
    float euler[3];                 /* 横滚、俯仰、偏航，单位为度 */
    float quaternion[4];            /* [w, x, y, z] */
    float temperature_c;
    bool temperature_valid;
    uint64_t timestamp_us;          /* 最后一条组成报文的接收任务时间 */
    uint32_t sequence;
    uint32_t communication_time_us; /* 所需报文的接收跨度 */
    uint32_t data_types;            /* 本组已收到的报文，取值为 DML1_DATA_* 的组合 */
} dml1_frame_t;

/* 复制最近一组样本。没有新鲜样本或 frame 为空时返回 false。 */
bool dml1_get_frame(dml1_frame_t *frame);
#endif

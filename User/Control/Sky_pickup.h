#ifndef SKY_PICKUP_H
#define SKY_PICKUP_H
#include <stdbool.h>
#include <stdint.h>

typedef enum
{
    SKY_PICKUP_IDLE, SKY_PICKUP_LOWER, SKY_PICKUP_TILT, SKY_PICKUP_CLOSE,
    SKY_PICKUP_SYNC, SKY_PICKUP_PRELIFT, SKY_PICKUP_RETRACT,
    SKY_PICKUP_DONE = 7,  // 保留原完成和故障编号
    SKY_PICKUP_FAULT,
    SKY_PICKUP_EXTEND,
    SKY_PLACE_EXTEND, SKY_PLACE_POSITION, SKY_PLACE_RELEASE, SKY_PLACE_RAISE,
    SKY_PLACE_UPRIGHT, SKY_PLACE_RETRACT, SKY_PLACE_LOWER,
    SKY_TOWER_UPRIGHT, SKY_TOWER_RAISE, SKY_TOWER_EXTEND, SKY_TOWER_GRAB, SKY_TOWER_CLOSE,
    SKY_TOWER_LIFT, SKY_TOWER_TILT, SKY_TOWER_WAIT, SKY_TOWER_RETURN, SKY_TOWER_LEVEL
} Sky_Pickup_State_t;

typedef struct
{
    Sky_Pickup_State_t state;
    int error;  // 1反馈 2超时 3指令拒绝 4未夹住 5姿态偏离 6启动未就绪 7放置坐标未配置或越界
    Sky_Pickup_State_t failed_step;
    float peak_drift_rad;  // 本次联动的最大绝对跟踪偏差，完成或故障后保留
    uint32_t peak_age_ms;  // 峰值时的绝对角反馈年龄
    float wrist_rad;  // 最近一次有效输出轴角度，故障时保留
    float command_rad, torque_nm;  // 联动时的斜坡指令与最近一次 MIT 反馈力矩
    uint32_t sync_ms;               // 从进入联动到开始回缩、取消或故障的时间
    uint32_t retract_ms;            // 从下发回缩到完成、取消或故障的时间
} Sky_Pickup_Status_t;

/* 控制任务内调用。启动前须完成升降及夹爪回零；以后由遥控层调用 Start。 */
void Sky_Pickup_Init(void);
bool Sky_Pickup_Start(void);
bool Sky_Place_Start(void);
bool Sky_Tower_Trigger(void);  // 首次夹起，翻转后再次触发放回
void Sky_Pickup_Update(void);
void Sky_Pickup_Cancel(void);
void Sky_Pickup_GetStatus(Sky_Pickup_Status_t *out);
bool Sky_Pickup_IsActive(void);
#endif

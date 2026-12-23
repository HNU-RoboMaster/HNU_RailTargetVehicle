#include "TargetMotor/target_motor.h"

#include <string.h>

#include "Bluetooth/bluetooth.h"
#include "Indicator/indicator.h"
#include "PID.h"
#include "can.h"
#include "cmsis_os2.h"
#include "dji_motor.h"
#include "drv_msg.h"
#include "ranging_task.h"

#define MOTOR_FEEDBACK_TIMEOUT_MS       100U
#define MODE_TRANSITION_STOP_MS         200U
#define ENDPOINT_REVERSAL_STOP_MS       200U
#define TRACK_COMMAND_DEADZONE          150
#define TRACK_REMOTE_RAMP_RPM_PER_SEC   900.0f
#define TRACK_AUTO_RAMP_RPM_PER_SEC     1500.0f
#define TRACK_BRAKE_STOP_RPM             30.0f
/* 自动平移提前减速停车: 距目标端 ≤BRAKE_START 起按距离线性降速, 到 STOP 附近停稳 */
#define AUTO_BRAKE_START_MM             1000    /* 开始减速的距离 (mm) */
#define AUTO_BRAKE_STOP_MM              300     /* 减速曲线归零距离 (mm) */
#define AUTO_ARRIVE_MM                  310     /* 到位判定距离 (mm), 触发换向 */
#define AUTO_ARRIVE_SPEED_RPM           30.0f   /* 减速区内实测转速低于该值视为已停稳:
                                                   低目标+摩擦可能停在 300 之前, 同样触发换向 */
#define AUTO_ARRIVE_SPEED_ZONE_MM       500     /* 只有进入该距离后,"已停稳"才视为到位;
                                                   避免刚进减速区/刚从静止起步就误判换向 */
#define AUTO_RANGING_VALID_TIMEOUT_MS   300U    /* 行进侧连续这么久没有有效距离 →
                                                   禁止自动平移并立即停车(防止盲开压墙) */
#define AUTO_STALL_ARM_DELAY_MS         800U    /* 换向/启动后给车加速起来的宽限时间;
                                                   超过后仍停稳才按"卡住"触发换向 */
#define ARMOR_COMMAND_DEADZONE          150
#define ARMOR_RAMP_RPM_PER_SEC          200.0f

/* 正方向(电机正转)对应的物理行进方向: 1 = 向右, 0 = 向左。
   本车 2026-10-13 实车实测为"正方向 = 向左"(TOF 重建后电机/传感器端别与霍尔时代相反),
   症状: 摇杆往右被"左端点"误拦、摇杆往左能开进已触发的左端点、自动模式错侧刹车。
   端点判定/刹车侧选择/阻断方向均随本宏翻转。 */
#define TRACK_POSITIVE_DIRECTION_IS_RIGHT 0
#define AUTO_MOVE_INITIAL_DIRECTION       (-1)

static motor_config_t track_motor_config =
{
    .motor_type = M3508,
    .hcan = &hcan1,
    .rx_id = 0x202U,
    .controller = NULL,
};

static motor_config_t armor_motor_config =
{
    .motor_type = GM6020,
    .hcan = &hcan1,
    .rx_id = 0x208U,
    .controller = NULL,
};

static pid_config_t track_pid_config =
{
    .Kp = 8.0f,
    .Ki = 0.0f,
    .Kd = 0.0f,
    .dt = 1.0f,
    .MaxOut = 6000.0f,
    .DeadBand = 1.0f,
    .IntegralLimit = 0.0f,
    .Improve = PID_IMPROVE_NONE,
};

static pid_config_t armor_pid_config =
{
    .Kp = 100.0f,
    .Ki = 0.1f,
    .Kd = 0.0f,
    .dt = 1.0f,
    .MaxOut = 30000.0f,
    /* 负死区: PID 库在 |Err|<=DeadBand 时会把 Output 直接清零(不看积分),
       速度过零点时会突然断输出引起振荡; 负值使 |Err|>DeadBand 恒成立以旁路该分支 */
    .DeadBand = -1.0f,
    .IntegralLimit = 30000.0f,
    .Improve = PID_Integral_Limit,
};

/* Encoder position outer loop. Its output is the reference for armor_pid. */
static pid_config_t armor_hold_pid_config =
{
    .Kp = 1.5f,
    .Ki = 0.0f,
    .Kd = 0.0f,
    .dt = 1.0f,
    .MaxOut = 60.0f,
    .DeadBand = 0.25f,
    .IntegralLimit = 0.0f,
    .Improve = PID_IMPROVE_NONE,
};

/* Dedicated zero-speed controller used only after the remote stick is released. */
static pid_config_t track_brake_pid_config =
{
    .Kp = 12.0f,
    .Ki = 0.0f,
    .Kd = 0.0f,
    .dt = 1.0f,
    .MaxOut = 4000.0f,
    .DeadBand = 0.0f,
    .IntegralLimit = 0.0f,
    .Improve = PID_IMPROVE_NONE,
};

static dji_motor_object_t *track_motor;
static dji_motor_object_t *armor_motor;
static pid_obj_t *track_pid;
static pid_obj_t *armor_pid;
static pid_obj_t *armor_hold_pid;
static pid_obj_t *track_brake_pid;
static float track_ramped_target_rpm;
static float armor_ramped_target_rpm;
static float armor_hold_target_angle;
static uint8_t armor_hold_active;
static uint32_t last_process_tick;
static uint32_t mode_transition_tick;
static uint32_t endpoint_stop_tick;
static uint8_t endpoint_stop_active;
static uint8_t last_mode;
static int8_t auto_move_direction;
static uint32_t approach_valid_tick;   /* 行进侧最近一次拿到有效距离的时刻 */
static uint8_t auto_stall_armed;        /* 换向后已确认车动起来(速度超过阈值) */
static uint32_t auto_reversal_tick;     /* 最近一次换向/进入自动平移的时刻 */

static publisher_t *pub_motor;
static subscriber_t *sub_bt;
static subscriber_t *sub_rng;

/* 订阅快照: sub_get_msg 失败时保持上一拍值 */
static bt_test_state_t s_bt_cmd;
static ranging_state_t s_rng;

/* PID 延迟清零请求: pid_calculate 在 motorTask 上下文执行,
   逻辑任务只置位, 由对应回调在 motorTask 内消费 */
static volatile uint8_t track_pid_clear_req;
static volatile uint8_t track_brake_pid_clear_req;
static volatile uint8_t armor_pid_clear_req;

static volatile target_motor_test_state_t s_motor_state;

static uint8_t motor_is_online(const dji_motor_object_t *motor, uint32_t now)
{
    return (uint8_t)((motor != NULL) &&
                     (motor->feedback_count > 0U) &&
                     ((now - motor->last_feedback_tick) <= MOTOR_FEEDBACK_TIMEOUT_MS));
}

static int16_t track_speed_control(dji_motor_measure_t measure)
{
    if (track_pid_clear_req)
    {
        track_pid_clear_req = 0U;
        if (track_pid != NULL) pid_clear(track_pid);
    }
    if (track_brake_pid_clear_req)
    {
        track_brake_pid_clear_req = 0U;
        if (track_brake_pid != NULL) pid_clear(track_brake_pid);
    }
    if ((!s_motor_state.track_control_enabled) || (track_pid == NULL))
    {
        s_motor_state.track_control_output = 0;
        return 0;
    }
    pid_obj_t *active_pid = s_motor_state.track_braking ?
                            track_brake_pid : track_pid;
    if (active_pid == NULL)
    {
        s_motor_state.track_control_output = 0;
        return 0;
    }
    const float output = pid_calculate(active_pid, (float)measure.speed_rpm,
                                       track_ramped_target_rpm);
    s_motor_state.track_control_output = (int16_t)output;
    return (int16_t)output;
}

static int16_t armor_speed_control(dji_motor_measure_t measure)
{
    if (armor_pid_clear_req)
    {
        armor_pid_clear_req = 0U;
        if (armor_pid != NULL) pid_clear(armor_pid);
    }
    if ((!s_motor_state.armor_control_enabled) || (armor_pid == NULL))
    {
        s_motor_state.armor_control_output = 0;
        return 0;
    }
    const float output = pid_calculate(armor_pid, (float)measure.speed_rpm,
                                       armor_ramped_target_rpm);
    s_motor_state.armor_control_output = (int16_t)output;
    return (int16_t)output;
}

static float ramp_towards(float current, float target, float max_step)
{
    if (current < target)
    {
        current += max_step;
        return (current > target) ? target : current;
    }
    if (current > target)
    {
        current -= max_step;
        return (current < target) ? target : current;
    }
    return current;
}

static uint8_t positive_endpoint_active(void)
{
#if TRACK_POSITIVE_DIRECTION_IS_RIGHT
    return s_rng.right_endpoint;
#else
    return s_rng.left_endpoint;
#endif
}

static uint8_t negative_endpoint_active(void)
{
#if TRACK_POSITIVE_DIRECTION_IS_RIGHT
    return s_rng.left_endpoint;
#else
    return s_rng.right_endpoint;
#endif
}

/**
 * @brief 行进方向一侧的测距距离(提前减速/到位判定用)
 * @param direction 当前自动行进方向
 * @param mm 输出: 距该端挡板的距离
 * @return 1 = 距离有效; 0 = 无效(超量程/信号弱)
 * @note   无效时跳过减速判定: 轨道中段超量程是常态(此时本就该全速);
 *         若传感器在减速区内失效, alive 超时链在 300ms 内兜底急停
 */
static uint8_t approach_distance_mm(int8_t direction, uint16_t *mm)
{
    uint16_t d;
    uint8_t valid;

#if TRACK_POSITIVE_DIRECTION_IS_RIGHT
    if (direction > 0) { d = s_rng.right_mm; valid = s_rng.right_valid; }
    else               { d = s_rng.left_mm;  valid = s_rng.left_valid; }
#else
    if (direction > 0) { d = s_rng.left_mm;  valid = s_rng.left_valid; }
    else               { d = s_rng.right_mm; valid = s_rng.right_valid; }
#endif

    if (!valid) return 0U;
    *mm = d;
    return 1U;
}

static void stop_track_immediately(void)
{
    track_ramped_target_rpm = 0.0f;
    s_motor_state.track_control_enabled = 0U;
    s_motor_state.track_control_output = 0;
    track_pid_clear_req = 1U;
}

static void handle_mode_change(uint8_t mode, uint32_t now)
{
    if (mode == last_mode) return;

    last_mode = mode;
    mode_transition_tick = now;
    endpoint_stop_active = 0U;
    auto_move_direction = AUTO_MOVE_INITIAL_DIRECTION;
    /* 先按"已超时"处理: 必须收到行进侧有效距离后才允许自动平移 */
    approach_valid_tick = now - (AUTO_RANGING_VALID_TIMEOUT_MS + 1U);
    auto_stall_armed = 0U;
    auto_reversal_tick = now;
    track_ramped_target_rpm = 0.0f;
    armor_ramped_target_rpm = 0.0f;
    armor_hold_active = 0U;
    s_motor_state.track_control_enabled = 0U;
    s_motor_state.armor_control_enabled = 0U;
    s_motor_state.track_control_output = 0;
    s_motor_state.armor_control_output = 0;
    track_pid_clear_req = 1U;
    armor_pid_clear_req = 1U;
    if (armor_hold_pid != NULL) pid_clear(armor_hold_pid);
}

void TargetMotor_Init(void)
{
    memset((void *)&s_motor_state, 0, sizeof(s_motor_state));
    track_pid = pid_register(&track_pid_config);
    armor_pid = pid_register(&armor_pid_config);
    armor_hold_pid = pid_register(&armor_hold_pid_config);
    track_brake_pid = pid_register(&track_brake_pid_config);
    track_motor = dji_motor_register(&track_motor_config, track_speed_control);
    armor_motor = dji_motor_register(&armor_motor_config, armor_speed_control);

    last_process_tick = HAL_GetTick();
    mode_transition_tick = last_process_tick;
    endpoint_stop_tick = last_process_tick;
    endpoint_stop_active = 0U;
    last_mode = BT_MODE_STOP;
    auto_move_direction = AUTO_MOVE_INITIAL_DIRECTION;
    approach_valid_tick = last_process_tick - (AUTO_RANGING_VALID_TIMEOUT_MS + 1U);
    auto_stall_armed = 0U;
    auto_reversal_tick = last_process_tick;
    armor_hold_target_angle = 0.0f;
    armor_hold_active = 0U;
    s_motor_state.auto_move_direction = auto_move_direction;
    s_motor_state.init_ok =
        (uint8_t)((track_pid != NULL) && (track_brake_pid != NULL) &&
                  (armor_pid != NULL) && (armor_hold_pid != NULL) &&
                  (track_motor != NULL) && (armor_motor != NULL));
}

static void target_motor_process(void)
{
    const uint32_t now = HAL_GetTick();
    uint32_t elapsed_ms = now - last_process_tick;
    last_process_tick = now;
    if (elapsed_ms > 20U) elapsed_ms = 20U;

    s_motor_state.track_online = motor_is_online(track_motor, now);
    s_motor_state.armor_online = motor_is_online(armor_motor, now);

    const uint8_t mode = s_bt_cmd.mode;
    handle_mode_change(mode, now);

    const uint8_t transition_complete =
        (uint8_t)((now - mode_transition_tick) >= MODE_TRANSITION_STOP_MS);
    const uint8_t common_safe =
        (uint8_t)(s_motor_state.init_ok &&
                  s_bt_cmd.link_online &&
                  (!s_bt_cmd.emergency_stop) &&
                  transition_complete);
    const uint8_t automatic_move_mode =
        (uint8_t)((mode == BT_MODE_AUTO_MOVE) || (mode == BT_MODE_AUTO_BOTH));
    const uint8_t automatic_rotate_mode =
        (uint8_t)((mode == BT_MODE_AUTO_ROTATE) || (mode == BT_MODE_AUTO_BOTH));

    if (endpoint_stop_active &&
        ((now - endpoint_stop_tick) >= ENDPOINT_REVERSAL_STOP_MS))
    {
        endpoint_stop_active = 0U;
    }

    /* 行进侧测距有效性: 有效帧刷新时间戳; 连续超时没有有效距离 →
       禁止自动平移并立即停车(防止置信度长期过低时"盲开"压墙) */
    uint16_t approach_mm = 0U;
    uint8_t have_distance = 0U;
    if (automatic_move_mode)
    {
        have_distance = approach_distance_mm(auto_move_direction, &approach_mm);
        if (have_distance)
            approach_valid_tick = now;
    }
    const uint8_t approach_valid =
        (uint8_t)((now - approach_valid_tick) <= AUTO_RANGING_VALID_TIMEOUT_MS);

    /* "停稳才算到位"的判定必须先确认车真的动起来过:
       换向后/刚启动时速度为 0, 加速需要时间; 若此时距离又落在到位区,
       不设这个门控就会立刻再次判定到位 → 反复换向卡死。
       宽限期内速度超过阈值即武装; 超过宽限期仍未动起来则视为真卡住, 允许换向 */
    const int16_t actual_speed = s_motor_state.track_speed_rpm;
    if (automatic_move_mode && (!endpoint_stop_active) &&
        (((auto_move_direction > 0) &&
          (actual_speed > (int16_t)AUTO_ARRIVE_SPEED_RPM)) ||
         ((auto_move_direction < 0) &&
          (actual_speed < -(int16_t)AUTO_ARRIVE_SPEED_RPM))))
    {
        auto_stall_armed = 1U;
    }
    const uint8_t stall_check_enabled =
        (uint8_t)((auto_stall_armed != 0U) ||
                  ((now - auto_reversal_tick) >= AUTO_STALL_ARM_DELAY_MS));

    const uint8_t ranging_ready = Ranging_AutomaticReady(&s_rng, now);
    if (common_safe && automatic_move_mode && ranging_ready &&
        s_motor_state.track_online && (!endpoint_stop_active))
    {
        const uint8_t speed_stopped =
            (uint8_t)(((actual_speed <= (int16_t)AUTO_ARRIVE_SPEED_RPM) &&
                       (actual_speed >= -(int16_t)AUTO_ARRIVE_SPEED_RPM)) ? 1U : 0U);
        const uint8_t reached_endpoint =
            (uint8_t)(((auto_move_direction > 0) && positive_endpoint_active()) ||
                      ((auto_move_direction < 0) && negative_endpoint_active()) ||
                      /* 提前减速到位: 距离降到归零附近, 视为到达端点换向
                         (端点硬限位保留为降速失败/超程时的兜底) */
                      (have_distance && (approach_mm <= AUTO_ARRIVE_MM)) ||
                      /* 到位点附近实际已停稳(低目标+摩擦可能停在 300 之前)也视为到位:
                         否则速度曲线渐近归零会卡在半路, 永远等不到换向;
                         必须先动起来过(stall_check_enabled), 避免加速慢触发反复换向 */
                      (have_distance &&
                       (approach_mm <= AUTO_ARRIVE_SPEED_ZONE_MM) &&
                       stall_check_enabled &&
                       speed_stopped));
        if (reached_endpoint)
        {
            auto_move_direction = (int8_t)-auto_move_direction;
            endpoint_stop_active = 1U;
            endpoint_stop_tick = now;
            auto_stall_armed = 0U;
            auto_reversal_tick = now;
            /* 新方向也需要先拿到有效距离才允许继续走 */
            approach_valid_tick = now - (AUTO_RANGING_VALID_TIMEOUT_MS + 1U);
            stop_track_immediately();
        }
    }
    s_motor_state.auto_move_direction = auto_move_direction;

    const uint8_t both_endpoints =
        (uint8_t)(s_rng.left_endpoint && s_rng.right_endpoint);
    const uint8_t automatic_move_allowed =
        (uint8_t)(automatic_move_mode && ranging_ready && approach_valid &&
                  (!endpoint_stop_active) && (!both_endpoints));
    const uint8_t safe_to_translate =
        (uint8_t)(common_safe && s_motor_state.track_online &&
                  ((mode == BT_MODE_REMOTE) || automatic_move_allowed));

    float track_requested_rpm = 0.0f;
    uint8_t in_brake_zone = 0U;
    if (safe_to_translate)
    {
        if (automatic_move_allowed)
        {
            track_requested_rpm = (float)auto_move_direction *
                                  (float)s_bt_cmd.auto_track_rpm;

            /* 提前减速: 距目标端 <BRAKE_START 起按距离线性降速, ≤STOP 归零 */
            if (have_distance && (approach_mm < AUTO_BRAKE_START_MM))
            {
                in_brake_zone = 1U;
                if (approach_mm <= AUTO_BRAKE_STOP_MM)
                {
                    track_requested_rpm = 0.0f;
                }
                else
                {
                    const float factor =
                        (float)(approach_mm - AUTO_BRAKE_STOP_MM) /
                        (float)(AUTO_BRAKE_START_MM - AUTO_BRAKE_STOP_MM);
                    track_requested_rpm *= factor;
                }
            }
        }
        else if ((s_bt_cmd.move_command > TRACK_COMMAND_DEADZONE) ||
                 (s_bt_cmd.move_command < -TRACK_COMMAND_DEADZONE))
        {
            const int32_t command = s_bt_cmd.move_command;
            const int32_t magnitude = (command < 0) ? -command : command;
            const float normalized =
                (float)(magnitude - TRACK_COMMAND_DEADZONE) /
                (float)(1000 - TRACK_COMMAND_DEADZONE);
            track_requested_rpm = normalized *
                (float)s_bt_cmd.remote_track_full_scale_rpm;
            /* Joystick X and the installed track motor have opposite signs. */
            if (command > 0) track_requested_rpm = -track_requested_rpm;
        }
    }

    const uint8_t requested_endpoint_blocked =
        (uint8_t)(((track_requested_rpm > 0.0f) && positive_endpoint_active()) ||
                  ((track_requested_rpm < 0.0f) && negative_endpoint_active()));
    const uint8_t moving_into_endpoint =
        (uint8_t)(((track_ramped_target_rpm > 0.0f) && positive_endpoint_active()) ||
                  ((track_ramped_target_rpm < 0.0f) && negative_endpoint_active()));
    if (requested_endpoint_blocked || moving_into_endpoint ||
        (automatic_move_mode && (!ranging_ready || !approach_valid ||
                                 both_endpoints || endpoint_stop_active)))
    {
        track_requested_rpm = 0.0f;
        stop_track_immediately();
    }

    float track_ramp_goal = track_requested_rpm;
    if ((mode == BT_MODE_REMOTE) && (track_requested_rpm == 0.0f))
    {
        /* Joystick released: request zero speed immediately and keep PID braking. */
        track_ramped_target_rpm = 0.0f;
        track_ramp_goal = 0.0f;
    }
    else if (((track_ramped_target_rpm > 0.0f) && (track_requested_rpm < 0.0f)) ||
             ((track_ramped_target_rpm < 0.0f) && (track_requested_rpm > 0.0f)))
    {
        track_ramp_goal = 0.0f;
    }
    if (in_brake_zone)
    {
        /* 减速区: 距离曲线本身连续, 直接作为目标交给速度环
           (1500rpm/s 的斜坡跟不上 500mm 内的减速需求) */
        track_ramped_target_rpm = track_requested_rpm;
    }
    else
    {
        const float track_ramp_rate = automatic_move_mode ?
                                      TRACK_AUTO_RAMP_RPM_PER_SEC :
                                      TRACK_REMOTE_RAMP_RPM_PER_SEC;
        track_ramped_target_rpm = ramp_towards(
            track_ramped_target_rpm, track_ramp_goal,
            track_ramp_rate * ((float)elapsed_ms / 1000.0f));
    }
    s_motor_state.track_braking =
        (uint8_t)((mode == BT_MODE_REMOTE) &&
                  (track_requested_rpm == 0.0f) &&
                  (((float)s_motor_state.track_speed_rpm > TRACK_BRAKE_STOP_RPM) ||
                   ((float)s_motor_state.track_speed_rpm < -TRACK_BRAKE_STOP_RPM)));
    if (!s_motor_state.track_braking)
    {
        track_brake_pid_clear_req = 1U;
    }
    s_motor_state.track_control_enabled =
        (uint8_t)(safe_to_translate && (!requested_endpoint_blocked) &&
                  (!endpoint_stop_active) &&
                  ((track_requested_rpm > 0.5f) ||
                   (track_requested_rpm < -0.5f) ||
                   s_motor_state.track_braking ||
                   (track_ramped_target_rpm > 0.5f) ||
                   (track_ramped_target_rpm < -0.5f)));
    s_motor_state.track_target_rpm = (int16_t)track_ramped_target_rpm;
    if (!s_motor_state.track_control_enabled)
    {
        s_motor_state.track_control_output = 0;
        track_pid_clear_req = 1U;
    }

    const uint8_t armor_hold_mode =
        (uint8_t)((mode == BT_MODE_REMOTE) || (mode == BT_MODE_AUTO_MOVE));
    const uint8_t safe_to_rotate =
        (uint8_t)(common_safe && s_motor_state.armor_online &&
                  (armor_hold_mode || automatic_rotate_mode));
    float armor_requested_rpm = 0.0f;
    uint8_t armor_rotation_commanded = 0U;
    if (safe_to_rotate)
    {
        if (automatic_rotate_mode)
        {
            armor_requested_rpm = (float)s_bt_cmd.auto_armor_rpm;
            armor_rotation_commanded = 1U;
        }
        else if ((s_bt_cmd.rotate_command > ARMOR_COMMAND_DEADZONE) ||
                 (s_bt_cmd.rotate_command < -ARMOR_COMMAND_DEADZONE))
        {
            const int32_t command = s_bt_cmd.rotate_command;
            const int32_t magnitude = (command < 0) ? -command : command;
            const float normalized =
                (float)(magnitude - ARMOR_COMMAND_DEADZONE) /
                (float)(1000 - ARMOR_COMMAND_DEADZONE);
            /* Quadratic response keeps small stick motions gentle. */
            armor_requested_rpm =
                (float)s_bt_cmd.remote_armor_full_scale_rpm *
                normalized * normalized;
            if (command < 0) armor_requested_rpm = -armor_requested_rpm;
            armor_rotation_commanded = 1U;
        }
    }

    if (!safe_to_rotate || armor_rotation_commanded)
    {
        armor_hold_active = 0U;
        if (armor_hold_pid != NULL) pid_clear(armor_hold_pid);
    }
    else if (armor_hold_mode && (armor_motor != NULL) &&
             (armor_hold_pid != NULL))
    {
        if (!armor_hold_active)
        {
            /* Capture the exact multi-turn encoder angle when rotation is released. */
            armor_hold_target_angle = armor_motor->measure.total_angle;
            armor_hold_active = 1U;
            pid_clear(armor_hold_pid);
        }
        armor_requested_rpm = pid_calculate(
            armor_hold_pid, armor_motor->measure.total_angle,
            armor_hold_target_angle);
    }

    float armor_ramp_goal = armor_requested_rpm;
    if (armor_hold_active)
    {
        /* Position outer loop already limits correction speed; do not delay it with the ramp. */
        armor_ramped_target_rpm = armor_requested_rpm;
    }
    else if (((armor_ramped_target_rpm > 0.0f) && (armor_requested_rpm < 0.0f)) ||
             ((armor_ramped_target_rpm < 0.0f) && (armor_requested_rpm > 0.0f)))
    {
        armor_ramp_goal = 0.0f;
    }
    if (!armor_hold_active)
    {
        armor_ramped_target_rpm = ramp_towards(
            armor_ramped_target_rpm, armor_ramp_goal,
            ARMOR_RAMP_RPM_PER_SEC * ((float)elapsed_ms / 1000.0f));
    }
    s_motor_state.armor_control_enabled =
        (uint8_t)(safe_to_rotate &&
                  (armor_hold_active || automatic_rotate_mode ||
                   (armor_ramped_target_rpm > 0.2f) ||
                   (armor_ramped_target_rpm < -0.2f)));
    s_motor_state.armor_target_rpm = (int16_t)armor_ramped_target_rpm;
    if (!s_motor_state.armor_control_enabled)
    {
        s_motor_state.armor_control_output = 0;
        armor_pid_clear_req = 1U;
    }

    if (track_motor != NULL)
    {
        s_motor_state.track_speed_rpm = track_motor->measure.speed_rpm;
        s_motor_state.track_current = track_motor->measure.real_current;
        s_motor_state.track_ecd = track_motor->measure.ecd;
        s_motor_state.track_temperature = track_motor->measure.temperature;
        s_motor_state.track_feedback_count = track_motor->feedback_count;
    }
    if (armor_motor != NULL)
    {
        s_motor_state.armor_speed_rpm = armor_motor->measure.speed_rpm;
        s_motor_state.armor_current = armor_motor->measure.real_current;
        s_motor_state.armor_ecd = armor_motor->measure.ecd;
        s_motor_state.armor_temperature = armor_motor->measure.temperature;
        s_motor_state.armor_feedback_count = armor_motor->feedback_count;
    }
}

void TargetMotorTaskEntry(void *argument)
{
    (void)argument;

    pub_motor = pub_register("motor_fdb", sizeof(target_motor_test_state_t));
    sub_bt = sub_register("bt_cmd", sizeof(bt_test_state_t));
    sub_rng = sub_register("ranging_fdb", sizeof(ranging_state_t));
    if ((pub_motor == NULL) || (sub_bt == NULL) || (sub_rng == NULL))
    {
        Indicator_FaultLatch();
        configASSERT(0);
    }

    for (;;)
    {
        (void)sub_get_msg(sub_bt, &s_bt_cmd);
        (void)sub_get_msg(sub_rng, &s_rng);
        target_motor_process();
        (void)pub_push_msg(pub_motor, (void *)&s_motor_state);
        osDelay(1);
    }
}

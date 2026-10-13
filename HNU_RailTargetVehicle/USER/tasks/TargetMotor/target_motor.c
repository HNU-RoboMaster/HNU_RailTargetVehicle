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
#define ARMOR_COMMAND_DEADZONE          150
#define ARMOR_RAMP_RPM_PER_SEC          200.0f

/* If the physical direction is opposite, change this value to 0. */
#define TRACK_POSITIVE_DIRECTION_IS_RIGHT 1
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
    .Kp = 50.0f,
    .Ki = 0.0f,
    .Kd = 0.0f,
    .dt = 1.0f,
    .MaxOut = 6000.0f,
    .DeadBand = 0.5f,
    .IntegralLimit = 0.0f,
    .Improve = PID_IMPROVE_NONE,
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

    const uint8_t ranging_ready = Ranging_AutomaticReady(&s_rng, now);
    if (common_safe && automatic_move_mode && ranging_ready &&
        s_motor_state.track_online && (!endpoint_stop_active))
    {
        const uint8_t reached_endpoint =
            (uint8_t)(((auto_move_direction > 0) && positive_endpoint_active()) ||
                      ((auto_move_direction < 0) && negative_endpoint_active()));
        if (reached_endpoint)
        {
            auto_move_direction = (int8_t)-auto_move_direction;
            endpoint_stop_active = 1U;
            endpoint_stop_tick = now;
            stop_track_immediately();
        }
    }
    s_motor_state.auto_move_direction = auto_move_direction;

    const uint8_t both_endpoints =
        (uint8_t)(s_rng.left_endpoint && s_rng.right_endpoint);
    const uint8_t automatic_move_allowed =
        (uint8_t)(automatic_move_mode && ranging_ready &&
                  (!endpoint_stop_active) && (!both_endpoints));
    const uint8_t safe_to_translate =
        (uint8_t)(common_safe && s_motor_state.track_online &&
                  ((mode == BT_MODE_REMOTE) || automatic_move_allowed));

    float track_requested_rpm = 0.0f;
    if (safe_to_translate)
    {
        if (automatic_move_allowed)
        {
            track_requested_rpm = (float)auto_move_direction *
                                  (float)s_bt_cmd.auto_track_rpm;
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
        (automatic_move_mode && (!ranging_ready || both_endpoints || endpoint_stop_active)))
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
    const float track_ramp_rate = automatic_move_mode ?
                                  TRACK_AUTO_RAMP_RPM_PER_SEC :
                                  TRACK_REMOTE_RAMP_RPM_PER_SEC;
    track_ramped_target_rpm = ramp_towards(
        track_ramped_target_rpm, track_ramp_goal,
        track_ramp_rate * ((float)elapsed_ms / 1000.0f));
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

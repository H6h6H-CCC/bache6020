#include "bache6020.h"

#include "can.h"
#include "dji_motor.h"
#include "pid.h"
#include "tim.h"
#include "usbd_cdc_if.h"

#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define BACHE6020_MOTOR_INDEX             0U
#define BACHE6020_FEEDBACK_TIMEOUT_MS     100U
#define BACHE6020_CONTROL_PERIOD_S        0.002f
#define BACHE6020_TARGET_MIN_MRPS         (-4000L)
#define BACHE6020_TARGET_MAX_MRPS         4000L
#define BACHE6020_ANGLE_MIN_MDEG          0L
#define BACHE6020_ANGLE_MAX_MDEG          360000L
#define BACHE6020_VOLTAGE_LIMIT           25000.0f
#define BACHE6020_TARGET_SLEW_RPM_S       1200.0f
#define BACHE6020_POSITION_KP_RPM_PER_DEG 6.0f
#define BACHE6020_POSITION_TOLERANCE_DEG  1.0f
#define BACHE6020_STARTUP_BOOST_CURRENT   20000.0f
#define BACHE6020_STARTUP_BOOST_MS        100U
#define BACHE6020_ECD_PER_REV             8192.0f
#define BACHE6020_DEG_PER_ECD             (360.0f / BACHE6020_ECD_PER_REV)
#define BACHE6020_RX_LINE_LENGTH          64U
#define BACHE6020_RX_QUEUE_LENGTH         4U
#define BACHE6020_STATUS_LENGTH           96U
#define BACHE6020_LED_BRIGHTNESS          50000U
#define BACHE6020_LED_BLINK_PERIOD_MS     250U

typedef struct
{
    uint8_t running;
    uint8_t motor_online;
    uint8_t position_mode;
    int32_t target_milli_rps;
    int32_t angle_target_mdeg;
    int32_t actual_angle_mdeg;
    int16_t actual_rpm;
} bache6020_state_t;

static volatile char g_rx_queue[BACHE6020_RX_QUEUE_LENGTH][BACHE6020_RX_LINE_LENGTH];
static volatile uint8_t g_rx_queue_head;
static volatile uint8_t g_rx_queue_tail;
static volatile char g_rx_line[BACHE6020_RX_LINE_LENGTH];
static volatile uint8_t g_rx_line_length;
static volatile uint8_t g_rx_line_overflow;

static bache6020_state_t g_state;
static uint8_t g_fault_latched;
static uint32_t g_last_feedback_tick;
static uint32_t g_startup_boost_tick;
static uint8_t g_startup_boost_active;
static int8_t g_last_rotation_direction;
static int8_t g_angle_direction;
static float g_target_rpm;
static float g_command_rpm;
static float g_angle_target_deg;
static pid_t g_speed_pid;
static char g_status_line[BACHE6020_STATUS_LENGTH];
static char g_tx_inflight[BACHE6020_STATUS_LENGTH];
static uint16_t g_status_length;
static uint8_t g_status_pending;
static volatile uint8_t g_tx_busy;
static uint32_t g_led_tick;
static uint8_t g_led_red_on;

static void Bache6020_SetLed(uint16_t red, uint16_t green, uint16_t blue)
{
    /* 板载 RGB LED 的 TIM5 通道顺序是蓝 CH1、绿 CH2、红 CH3。 */
    __HAL_TIM_SET_COMPARE(&htim5, TIM_CHANNEL_1, blue);
    __HAL_TIM_SET_COMPARE(&htim5, TIM_CHANNEL_2, green);
    __HAL_TIM_SET_COMPARE(&htim5, TIM_CHANNEL_3, red);
}

static void Bache6020_UpdateLed(uint32_t now_ms)
{
    if ((g_state.motor_online == 0U) || (g_fault_latched != 0U))
    {
        if ((uint32_t)(now_ms - g_led_tick) >= BACHE6020_LED_BLINK_PERIOD_MS)
        {
            g_led_tick = now_ms;
            g_led_red_on ^= 1U;
        }
        Bache6020_SetLed(g_led_red_on ? BACHE6020_LED_BRIGHTNESS : 0U,
                         0U, 0U);
    }
    else if (g_state.running == 0U)
    {
        g_led_red_on = 1U;
        Bache6020_SetLed(0U, 0U, BACHE6020_LED_BRIGHTNESS);
    }
    else if (g_state.position_mode != 0U)
    {
        g_led_red_on = 1U;
        Bache6020_SetLed(BACHE6020_LED_BRIGHTNESS,
                         BACHE6020_LED_BRIGHTNESS, 0U);
    }
    else
    {
        g_led_red_on = 1U;
        Bache6020_SetLed(0U, BACHE6020_LED_BRIGHTNESS, 0U);
    }
}

static int32_t Bache6020_ParseInteger(const char *text, uint8_t *valid)
{
    char *end;
    long value;

    while ((*text == ' ') || (*text == '\t'))
    {
        text++;
    }
    if (*text == '\0')
    {
        *valid = 0U;
        return 0L;
    }

    errno = 0;
    value = strtol(text, &end, 10);
    if ((end == text) || (errno == ERANGE))
    {
        *valid = 0U;
        return 0L;
    }
    while ((*end == ' ') || (*end == '\t') || (*end == '\r'))
    {
        end++;
    }
    if (*end != '\0')
    {
        *valid = 0U;
        return 0L;
    }

    *valid = 1U;
    return (int32_t)value;
}

static float Bache6020_ShortestAngleError(float target_deg, float current_deg)
{
    float error = target_deg - current_deg;

    while (error >= 180.0f)
    {
        error -= 360.0f;
    }
    while (error < -180.0f)
    {
        error += 360.0f;
    }
    return error;
}

static float Bache6020_ApplyRotationDirection(float error_deg, int8_t direction)
{
    /* 正反两个方向到正对面角度的弧长相同，按当前速度方向选弧。 */
    if ((error_deg <= -179.999f) && (direction > 0))
    {
        return 180.0f;
    }
    if ((error_deg >= 179.999f) && (direction < 0))
    {
        return -180.0f;
    }
    return error_deg;
}

static void Bache6020_ClearPosition(void)
{
    g_state.position_mode = 0U;
    g_state.angle_target_mdeg = -1L;
    g_angle_target_deg = 0.0f;
    g_angle_direction = 0;
}

static void Bache6020_ClearController(void)
{
    PID_Clear(&g_speed_pid);
    Bache6020_ClearPosition();
    g_target_rpm = 0.0f;
    g_command_rpm = 0.0f;
    g_state.target_milli_rps = 0L;
    g_state.running = 0U;
    g_startup_boost_active = 0U;
}

static void Bache6020_SendVoltage(int16_t voltage)
{
    /* 只控制 ID1，其他三个通道明确归零。 */
    (void)DJI_6020_SendVoltage(&hcan1, voltage, 0, 0, 0);
}

static void Bache6020_UpdateStatusLine(void)
{
    int length;

    length = snprintf(g_status_line, sizeof(g_status_line),
                      "STATE %u %u %ld %d %u %ld %ld\n",
                      (unsigned int)g_state.running,
                      (unsigned int)g_state.motor_online,
                      (long)g_state.target_milli_rps,
                      (int)g_state.actual_rpm,
                      (unsigned int)g_state.position_mode,
                      (long)g_state.angle_target_mdeg,
                      (long)g_state.actual_angle_mdeg);
    if ((length > 0) && ((size_t)length < sizeof(g_status_line)))
    {
        g_status_length = (uint16_t)length;
        g_status_pending = 1U;
    }
}

static void Bache6020_TrySendStatus(void)
{
    if ((g_status_pending == 0U) || (g_tx_busy != 0U))
    {
        return;
    }

    memcpy(g_tx_inflight, g_status_line, g_status_length);
    g_tx_busy = 1U;
    if (CDC_Transmit_FS((uint8_t *)g_tx_inflight, g_status_length) == USBD_OK)
    {
        g_status_pending = 0U;
    }
    else
    {
        g_tx_busy = 0U;
    }
}

static uint8_t Bache6020_PopLine(char *line)
{
    uint8_t primask;
    uint8_t tail;

    primask = __get_PRIMASK();
    __disable_irq();
    if (g_rx_queue_tail == g_rx_queue_head)
    {
        if (primask == 0U)
        {
            __enable_irq();
        }
        return 0U;
    }

    tail = g_rx_queue_tail;
    memcpy(line, (const void *)g_rx_queue[tail], BACHE6020_RX_LINE_LENGTH);
    g_rx_queue_tail = (uint8_t)((tail + 1U) % BACHE6020_RX_QUEUE_LENGTH);
    if (primask == 0U)
    {
        __enable_irq();
    }
    return 1U;
}

static void Bache6020_HandleLine(const char *line)
{
    char command[16];
    char argument[48];
    char extra;
    int fields;
    int32_t value;
    int32_t current_angle_mdeg;
    float current_angle_deg;
    float angle_error_deg;
    int8_t current_direction;
    uint8_t valid;
    dji_6020_feedback_t motor = {0};

    fields = sscanf(line, "%15s %47s %c", command, argument, &extra);
    if (fields <= 0)
    {
        return;
    }

    if (strcmp(command, "STOP") == 0)
    {
        if (fields != 1)
        {
            return;
        }
        Bache6020_ClearController();
        g_fault_latched = 0U;
        Bache6020_SendVoltage(0);
        Bache6020_UpdateStatusLine();
        return;
    }
    if (strcmp(command, "STATUS") == 0)
    {
        if (fields != 1)
        {
            return;
        }
        Bache6020_UpdateStatusLine();
        return;
    }
    if ((strcmp(command, "START") == 0) && (fields == 2))
    {
        value = Bache6020_ParseInteger(argument, &valid);
        if ((valid == 0U) ||
            (value < BACHE6020_TARGET_MIN_MRPS) ||
            (value > BACHE6020_TARGET_MAX_MRPS))
        {
            return;
        }
        if (value == 0L)
        {
            Bache6020_ClearController();
            g_fault_latched = 0U;
            Bache6020_SendVoltage(0);
            Bache6020_UpdateStatusLine();
            return;
        }

        DJI_6020_GetFeedback(BACHE6020_MOTOR_INDEX, &motor);
        g_state.motor_online = (uint8_t)((motor.update_tick_ms != 0U) &&
            ((uint32_t)(HAL_GetTick() - motor.update_tick_ms) <=
             BACHE6020_FEEDBACK_TIMEOUT_MS));
        if (g_state.motor_online == 0U)
        {
            Bache6020_ClearController();
            g_fault_latched = 1U;
            Bache6020_UpdateStatusLine();
            return;
        }

        g_fault_latched = 0U;
        g_state.running = 1U;
        g_state.target_milli_rps = value;
        g_target_rpm = (float)value * 0.06f;
        g_startup_boost_tick = HAL_GetTick();
        g_startup_boost_active = (motor.speed_rpm == 0) ? 1U : 0U;
        g_last_feedback_tick = motor.update_tick_ms;
        Bache6020_ClearPosition();
        PID_Clear(&g_speed_pid);
        Bache6020_UpdateStatusLine();
        return;
    }
    if ((strcmp(command, "ANGLE") != 0) || (fields != 2))
    {
        return;
    }

    value = Bache6020_ParseInteger(argument, &valid);
    if ((valid == 0U) ||
        (value < BACHE6020_ANGLE_MIN_MDEG) ||
        (value > BACHE6020_ANGLE_MAX_MDEG))
    {
        return;
    }
    if ((g_state.running == 0U) || (g_target_rpm == 0.0f))
    {
        Bache6020_UpdateStatusLine();
        return;
    }

    DJI_6020_GetFeedback(BACHE6020_MOTOR_INDEX, &motor);
    g_state.motor_online = (uint8_t)((motor.update_tick_ms != 0U) &&
        ((uint32_t)(HAL_GetTick() - motor.update_tick_ms) <=
         BACHE6020_FEEDBACK_TIMEOUT_MS));
    if (g_state.motor_online == 0U)
    {
        Bache6020_UpdateStatusLine();
        return;
    }

    current_angle_deg = (float)motor.ecd * BACHE6020_DEG_PER_ECD;
    if (motor.speed_rpm > 0)
    {
        current_direction = 1;
        g_last_rotation_direction = current_direction;
    }
    else if (motor.speed_rpm < 0)
    {
        current_direction = -1;
        g_last_rotation_direction = current_direction;
    }
    else if (g_target_rpm > 0.0f)
    {
        /* 反馈转速为零时，以当前转速命令定向，避免沿用上次运行的方向。 */
        current_direction = 1;
    }
    else if (g_target_rpm < 0.0f)
    {
        /* 电机静止时还没有新的速度反馈，角度定位应跟随本次启动方向。 */
        current_direction = -1;
    }
    else if (g_last_rotation_direction != 0)
    {
        current_direction = g_last_rotation_direction;
    }
    else
    {
        Bache6020_UpdateStatusLine();
        return;
    }
    angle_error_deg = Bache6020_ApplyRotationDirection(
        Bache6020_ShortestAngleError((float)value * 0.001f, current_angle_deg),
        current_direction);
    current_angle_mdeg = (int32_t)(current_angle_deg * 1000.0f + 0.5f);
    if (current_angle_mdeg >= 360000L)
    {
        current_angle_mdeg = 0L;
    }

    if ((angle_error_deg <= BACHE6020_POSITION_TOLERANCE_DEG) &&
        (angle_error_deg >= -BACHE6020_POSITION_TOLERANCE_DEG))
    {
        Bache6020_ClearPosition();
        Bache6020_UpdateStatusLine();
        return;
    }
    if (((current_direction > 0) && (angle_error_deg < 0.0f)) ||
        ((current_direction < 0) && (angle_error_deg > 0.0f)))
    {
        Bache6020_UpdateStatusLine();
        return;
    }

    g_state.position_mode = 1U;
    g_state.angle_target_mdeg = value;
    g_angle_target_deg = (float)value * 0.001f;
    g_angle_direction = current_direction;
    Bache6020_UpdateStatusLine();
}

static void Bache6020_ProcessCommands(void)
{
    char line[BACHE6020_RX_LINE_LENGTH];
    uint8_t count = 0U;

    while ((count < BACHE6020_RX_QUEUE_LENGTH) && Bache6020_PopLine(line))
    {
        Bache6020_HandleLine(line);
        count++;
    }
}

void Bache6020_USB_Receive(const uint8_t *data, uint32_t length)
{
    uint32_t i;

    for (i = 0U; i < length; i++)
    {
        if (data[i] == '\n')
        {
            if ((g_rx_line_overflow == 0U) &&
                (g_rx_line_length < BACHE6020_RX_LINE_LENGTH))
            {
                g_rx_line[g_rx_line_length] = '\0';
                if (((uint8_t)(g_rx_queue_head + 1U) % BACHE6020_RX_QUEUE_LENGTH) !=
                    g_rx_queue_tail)
                {
                    memcpy((void *)g_rx_queue[g_rx_queue_head],
                           (const void *)g_rx_line, g_rx_line_length + 1U);
                    g_rx_queue_head = (uint8_t)((g_rx_queue_head + 1U) %
                                                BACHE6020_RX_QUEUE_LENGTH);
                }
            }
            g_rx_line_length = 0U;
            g_rx_line_overflow = 0U;
        }
        else if (g_rx_line_overflow == 0U)
        {
            if ((data[i] != '\0') &&
                (g_rx_line_length + 1U < BACHE6020_RX_LINE_LENGTH))
            {
                g_rx_line[g_rx_line_length++] = (char)data[i];
            }
            else if (data[i] != '\0')
            {
                g_rx_line_overflow = 1U;
            }
        }
    }
}

void Bache6020_USB_ResetRx(void)
{
    uint8_t primask = __get_PRIMASK();

    __disable_irq();
    g_rx_queue_head = 0U;
    g_rx_queue_tail = 0U;
    g_rx_line_length = 0U;
    g_rx_line_overflow = 0U;
    if (primask == 0U)
    {
        __enable_irq();
    }
}

void Bache6020_USB_ResetTx(void)
{
    g_tx_busy = 0U;
    g_status_pending = 0U;
}

void Bache6020_USB_TxComplete(void)
{
    g_tx_busy = 0U;
}

void Bache6020_Init(void)
{
    Bache6020_USB_ResetRx();
    memset(&g_state, 0, sizeof(g_state));
    g_state.angle_target_mdeg = -1L;
    g_fault_latched = 0U;
    g_last_feedback_tick = 0U;
    g_startup_boost_tick = HAL_GetTick();
    g_startup_boost_active = 0U;
    g_led_tick = HAL_GetTick();
    g_led_red_on = 1U;
    g_last_rotation_direction = 0;
    g_angle_direction = 0;
    g_target_rpm = 0.0f;
    g_command_rpm = 0.0f;
    g_angle_target_deg = 0.0f;
    g_status_length = 0U;
    g_status_pending = 0U;
    g_tx_busy = 0U;
    PID_Init(&g_speed_pid, 70.0f, 1.0f, 0.0f,
             10000.0f, BACHE6020_VOLTAGE_LIMIT);
    Bache6020_SendVoltage(0);
}

void Bache6020_Update(void)
{
    dji_6020_feedback_t motor = {0};
    uint32_t now_ms = HAL_GetTick();
    float voltage;
    float speed_target_rpm;
    float angle_error_deg;
    float base_speed_rpm;
    float max_speed_rpm;
    int16_t voltage_command;

    Bache6020_ProcessCommands();
    DJI_6020_GetFeedback(BACHE6020_MOTOR_INDEX, &motor);
    g_state.actual_rpm = motor.speed_rpm;
    g_state.actual_angle_mdeg =
        (int32_t)((float)motor.ecd * BACHE6020_DEG_PER_ECD * 1000.0f + 0.5f);
    if (motor.speed_rpm > 0)
    {
        g_last_rotation_direction = 1;
    }
    else if (motor.speed_rpm < 0)
    {
        g_last_rotation_direction = -1;
    }
    g_state.motor_online = (uint8_t)((motor.update_tick_ms != 0U) &&
        ((uint32_t)(now_ms - motor.update_tick_ms) <= BACHE6020_FEEDBACK_TIMEOUT_MS));

    if ((motor.update_tick_ms != 0U) &&
        (motor.update_tick_ms != g_last_feedback_tick))
    {
        if ((g_last_feedback_tick != 0U) &&
            ((uint32_t)(motor.update_tick_ms - g_last_feedback_tick) >
             BACHE6020_FEEDBACK_TIMEOUT_MS))
        {
            g_fault_latched = 1U;
            Bache6020_ClearController();
        }
        g_last_feedback_tick = motor.update_tick_ms;
    }

    Bache6020_UpdateLed(now_ms);

    /* STATE 合并回包始终携带最新反馈角度和转速。 */
    if (g_status_pending != 0U)
    {
        Bache6020_UpdateStatusLine();
    }

    if (g_state.motor_online == 0U)
    {
        g_fault_latched = 1U;
        Bache6020_ClearController();
        Bache6020_SendVoltage(0);
        Bache6020_TrySendStatus();
        return;
    }
    if ((g_state.running == 0U) || (g_fault_latched != 0U))
    {
        Bache6020_SendVoltage(0);
        Bache6020_TrySendStatus();
        return;
    }

    if (g_command_rpm < g_target_rpm)
    {
        g_command_rpm += BACHE6020_TARGET_SLEW_RPM_S * BACHE6020_CONTROL_PERIOD_S;
        if (g_command_rpm > g_target_rpm)
        {
            g_command_rpm = g_target_rpm;
        }
    }
    else if (g_command_rpm > g_target_rpm)
    {
        g_command_rpm -= BACHE6020_TARGET_SLEW_RPM_S * BACHE6020_CONTROL_PERIOD_S;
        if (g_command_rpm < g_target_rpm)
        {
            g_command_rpm = g_target_rpm;
        }
    }

    speed_target_rpm = g_command_rpm;
    if (g_state.position_mode != 0U)
    {
        angle_error_deg = Bache6020_ApplyRotationDirection(
            Bache6020_ShortestAngleError(
                g_angle_target_deg, (float)motor.ecd * BACHE6020_DEG_PER_ECD),
            g_angle_direction);
        if ((angle_error_deg <= BACHE6020_POSITION_TOLERANCE_DEG) &&
            (angle_error_deg >= -BACHE6020_POSITION_TOLERANCE_DEG))
        {
            /* 到达目标时不清速度控制器，直接恢复 START 设定的连续速度。 */
            Bache6020_ClearPosition();
        }
        else if (((g_angle_direction > 0) && (angle_error_deg < 0.0f)) ||
                 ((g_angle_direction < 0) && (angle_error_deg > 0.0f)))
        {
            /* 编码器已沿定位方向跨过目标，恢复原速度并继续转动。 */
            Bache6020_ClearPosition();
        }
        else
        {
            /* 定位速度限定在当前连续转速的 1 到 3 倍，避免目标附近降到静摩擦以下。 */
            base_speed_rpm = (g_target_rpm >= 0.0f) ? g_target_rpm : -g_target_rpm;
            max_speed_rpm = base_speed_rpm * 3.0f;
            speed_target_rpm = angle_error_deg * BACHE6020_POSITION_KP_RPM_PER_DEG;
            if (speed_target_rpm > max_speed_rpm)
            {
                speed_target_rpm = max_speed_rpm;
            }
            if (speed_target_rpm < -max_speed_rpm)
            {
                speed_target_rpm = -max_speed_rpm;
            }
            if ((g_angle_direction > 0) && (speed_target_rpm < base_speed_rpm))
            {
                speed_target_rpm = base_speed_rpm;
            }
            else if ((g_angle_direction < 0) && (speed_target_rpm > -base_speed_rpm))
            {
                speed_target_rpm = -base_speed_rpm;
            }
        }
    }

    voltage = PID_Update(&g_speed_pid, speed_target_rpm, (float)motor.speed_rpm);
    if (g_startup_boost_active != 0U)
    {
        if ((motor.speed_rpm != 0) ||
            ((uint32_t)(now_ms - g_startup_boost_tick) >=
             BACHE6020_STARTUP_BOOST_MS))
        {
            g_startup_boost_active = 0U;
        }
        else if ((speed_target_rpm > 0.0f) &&
                 (voltage < BACHE6020_STARTUP_BOOST_CURRENT))
        {
            /* 静止起步时短暂提高正向电流，帮助电机越过静摩擦。 */
            voltage = BACHE6020_STARTUP_BOOST_CURRENT;
        }
        else if ((speed_target_rpm < 0.0f) &&
                 (voltage > -BACHE6020_STARTUP_BOOST_CURRENT))
        {
            /* 反向起步使用相同的短时电流补偿。 */
            voltage = -BACHE6020_STARTUP_BOOST_CURRENT;
        }
    }
    if (voltage > BACHE6020_VOLTAGE_LIMIT)
    {
        voltage = BACHE6020_VOLTAGE_LIMIT;
    }
    if (voltage < -BACHE6020_VOLTAGE_LIMIT)
    {
        voltage = -BACHE6020_VOLTAGE_LIMIT;
    }
    voltage_command = (int16_t)voltage;
    Bache6020_SendVoltage(voltage_command);
    Bache6020_TrySendStatus();
}

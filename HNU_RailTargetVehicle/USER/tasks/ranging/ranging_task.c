#include "ranging_task.h"

#include <string.h>

#include "Indicator/indicator.h"
#include "cmsis_os2.h"
#include "drv_msg.h"
#include "main.h"

#define HALL_CONFIRM_SAMPLES  3U
#define HALL_SAMPLE_PERIOD_MS 5U

static ranging_state_t s_rng;
static publisher_t *pub_rng;

static uint8_t left_active_count;
static uint8_t left_release_count;
static uint8_t right_active_count;
static uint8_t right_release_count;

static void update_hall_endpoint(volatile uint8_t *endpoint,
                                          uint8_t raw_active,
                                          uint8_t *active_count,
                                          uint8_t *release_count)
{
    if (raw_active)
    {
        *release_count = 0U;
        if (*active_count < HALL_CONFIRM_SAMPLES) (*active_count)++;
        if (*active_count >= HALL_CONFIRM_SAMPLES) *endpoint = 1U;
    }
    else
    {
        *active_count = 0U;
        if (*release_count < HALL_CONFIRM_SAMPLES) (*release_count)++;
        if (*release_count >= HALL_CONFIRM_SAMPLES) *endpoint = 0U;
    }
}

uint8_t Ranging_AutomaticReady(const ranging_state_t *state, uint32_t now)
{
    if (state == NULL) return 0U;

    return (uint8_t)(state->init_ok &&
                     state->left_alive &&
                     state->right_alive &&
                     ((now - state->left_update_tick) <=
                      RANGING_DATA_TIMEOUT_MS) &&
                     ((now - state->right_update_tick) <=
                      RANGING_DATA_TIMEOUT_MS));
}

void RangingTaskEntry(void *argument)
{
    (void)argument;
    memset(&s_rng, 0, sizeof(s_rng));

    s_rng.init_ok = 1U;
    s_rng.left_alive = 1U;
    s_rng.right_alive = 1U;

    pub_rng = pub_register("ranging_fdb", sizeof(ranging_state_t));
    if (pub_rng == NULL)
    {
        Indicator_FaultLatch();
        configASSERT(0);
    }

    for (;;)
    {
        const uint32_t now = HAL_GetTick();
        const uint8_t left_raw_active =
            (uint8_t)(HAL_GPIO_ReadPin(HALL_LEFT_GPIO_Port, HALL_LEFT_Pin) ==
                      GPIO_PIN_RESET);
        const uint8_t right_raw_active =
            (uint8_t)(HAL_GPIO_ReadPin(HALL_RIGHT_GPIO_Port, HALL_RIGHT_Pin) ==
                      GPIO_PIN_RESET);

        /* ES3144 module digital output is active low. */
        s_rng.left_valid = left_raw_active;
        s_rng.right_valid = right_raw_active;
        s_rng.left_update_tick = now;
        s_rng.right_update_tick = now;

        update_hall_endpoint(&s_rng.left_endpoint,
                             left_raw_active,
                             &left_active_count, &left_release_count);
        update_hall_endpoint(&s_rng.right_endpoint,
                             right_raw_active,
                             &right_active_count, &right_release_count);

        (void)pub_push_msg(pub_rng, (void *)&s_rng);

        osDelay(HALL_SAMPLE_PERIOD_MS);
    }
}

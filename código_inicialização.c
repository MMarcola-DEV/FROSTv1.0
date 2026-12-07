#include "main.h"
#include <stdbool.h>
#include <stdint.h>

/* ============================================================================
 * CHECAGEM INICIAL DE OPERACAO DAS VENTOINHAS (DURACAO: 1 SEGUNDO)
 * ============================================================================ */

#define CHECK_DURATION_MS     1000U          /* Janela total do teste: 1 segundo */
#define PULSES_PER_REV        2U             /* Pulsos por volta (sensor Hall) */
#define TIMER_TICK_HZ         1000000U       /* 1 MHz -> 1 tick = 1 us no Timer */

/* Pinos e Timer (ajuste conforme o seu .ioc) */
#define OPTO1_PORT            GPIOA
#define OPTO1_PIN             GPIO_PIN_0     /* Comando para o MOSFET conduzir */

#define OPTO2_PORT            GPIOA
#define OPTO2_PIN             GPIO_PIN_1     /* Feedback de corrente no MOSFET */

#define RPM_TIMER             htim2          /* Timer em Input Capture (Opto 3) */
#define RPM_CHANNEL           TIM_CHANNEL_1

extern TIM_HandleTypeDef htim2;

/* Variaveis simples para contar os pulsos de RPM durante o teste de 1s */
static volatile uint32_t g_pulse_count = 0U;
static volatile uint32_t g_last_capture = 0U;
static volatile uint32_t g_last_period_ticks = 0U;
static volatile uint8_t  g_has_prev_edge = 0U;

typedef struct {
    bool mosfet_saw_current; /* Opto 2 acusou corrente/alimentacao durante o teste */
    bool fan_spun_ok;        /* Chegou pulso de giro (Opto 3) durante o teste */
    uint32_t pulses_seen;    /* Total de pulsos contados no 1 segundo */
    float measured_rpm;      /* RPM calculado a partir do ultimo periodo medido */
    bool ready_for_duty;     /* Resumo: "ventoinha OK e pronta para operar" */
} Startup_Check_Result_t;

/* Interrupcao do Timer (Opto 3): conta pulsos e mede intervalo entre bordas */
void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef *htim)
{
    if ((htim != NULL) && (htim->Instance == RPM_TIMER.Instance)) {
        uint32_t now_tick = HAL_TIM_ReadCapturedValue(htim, RPM_CHANNEL);

        g_pulse_count++;

        if (g_has_prev_edge) {
            if (now_tick >= g_last_capture) {
                g_last_period_ticks = now_tick - g_last_capture;
            } else {
                g_last_period_ticks = (htim->Init.Period - g_last_capture) + now_tick + 1U;
            }
        } else {
            g_has_prev_edge = 1U;
        }

        g_last_capture = now_tick;
    }
}

/* Executa a checagem por 1 segundo na partida e desliga a ventoinha ao final */
static Startup_Check_Result_t Run_Fan_Startup_Check_1s(void)
{
    Startup_Check_Result_t result = {0};

    /* Zera contadores antes de iniciar o teste */
    g_pulse_count = 0U;
    g_last_period_ticks = 0U;
    g_has_prev_edge = 0U;

    /* Inicia captura de pulsos do Opto 3 e libera o MOSFET via Opto 1 */
    HAL_TIM_IC_Start_IT(&RPM_TIMER, RPM_CHANNEL);
    HAL_GPIO_WritePin(OPTO1_PORT, OPTO1_PIN, GPIO_PIN_SET);

    uint32_t start_ms = HAL_GetTick();

    /* Monitora durante exatamente 1000 ms (1 segundo) */
    while ((HAL_GetTick() - start_ms) < CHECK_DURATION_MS) {
        if (HAL_GPIO_ReadPin(OPTO2_PORT, OPTO2_PIN) == GPIO_PIN_SET) {
            result.mosfet_saw_current = true;
        }
        HAL_Delay(10);
    }

    /* Encerra o 1 segundo: desliga a ventoinha (Opto 1 em 0) e para captura */
    HAL_GPIO_WritePin(OPTO1_PORT, OPTO1_PIN, GPIO_PIN_RESET);
    HAL_TIM_IC_Stop_IT(&RPM_TIMER, RPM_CHANNEL);

    /* Coleta dados de giro para a master */
    result.pulses_seen = g_pulse_count;
    result.fan_spun_ok = (g_pulse_count > 0U);

    if (g_last_period_ticks > 0U) {
        float period_sec = (float)g_last_period_ticks / (float)TIMER_TICK_HZ;
        float freq_hz = 1.0f / period_sec;
        result.measured_rpm = (freq_hz * 60.0f) / (float)PULSES_PER_REV;
    }

    /* Ventoinha girou e teve retorno de corrente -> pronta para quando precisar */
    result.ready_for_duty = (result.mosfet_saw_current && result.fan_spun_ok);

    return result;
}

int main(void)
{
    HAL_Init();
    /* SystemClock_Config(); MX_GPIO_Init(); MX_TIM2_Init(); */

    /* Garante Opto 1 desligado antes de rodar o protocolo */
    HAL_GPIO_WritePin(OPTO1_PORT, OPTO1_PIN, GPIO_PIN_RESET);

    /* Roda a checagem de 1 segundo assim que o sistema liga */
    Startup_Check_Result_t check = Run_Fan_Startup_Check_1s();

    /* Aqui a master ja tem `check.fan_spun_ok`, `check.mosfet_saw_current`,
     * `check.measured_rpm` e `check.ready_for_duty`, com a ventoinha ja desligada. */
    (void)check;

    while (1) {
        /* Segue para a operacao normal do sistema (ex.: controle de 35 C) */
        HAL_Delay(100);
    }
}

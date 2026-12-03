#include "main.h"
#include <stdbool.h>
#include <stdint.h>

/* ============================================================================
 * CONFIGURACOES GERAIS DO SISTEMA DE VENTOINHAS (LADO 3,3 V - MASTER)
 * ============================================================================ */

#define FAN_NUM_CELLS         24U      /* 4 grupos x 6 celulas = 24 temperaturas */
#define FAN_TEMP_ON_C         35.0f    /* Aciona Optoacoplador 1 ao atingir 35 C */
#define FAN_TEMP_OFF_C        34.0f    /* Desliga em 34 C (histerese evita trepidacao na borda) */
#define FAN_PULSES_PER_REV    2U       /* Pulsos por volta do sensor Hall (padrao ventoinha 4 vias) */
#define FAN_RPM_TIMEOUT_MS    1000U    /* Tempo sem pulso (ms) para considerar RPM = 0 */
#define FAN_RPM_TIMER_HZ      1000000U /* Frequencia de contagem do Timer de RPM (ex.: 1 MHz) */

/* Mapeamento de pinos e periféricos (ajuste conforme o seu .ioc / esquema da PCI) */
#define OPTO1_CMD_PORT        GPIOA
#define OPTO1_CMD_PIN         GPIO_PIN_0
#define OPTO1_ACTIVE_STATE    GPIO_PIN_SET   /* Nivel 1 (3,3 V) quando ativo */

#define OPTO2_FB_PORT         GPIOA
#define OPTO2_FB_PIN          GPIO_PIN_1
#define OPTO2_ACTIVE_STATE    GPIO_PIN_SET   /* Ajuste para RESET se o circuito for ativo em 0 */

#define OPTO3_RPM_TIMER       htim2          /* Handle do Timer configurado em Input Capture */
#define OPTO3_RPM_CHANNEL     TIM_CHANNEL_1  /* Canal do Timer ligado ao Optoacoplador 3 */

/* Handles gerados pelo STM32CubeMX (descomente se ja existirem no seu projeto) */
extern TIM_HandleTypeDef htim2;

/* ============================================================================
 * ESTRUTURAS DE DADOS DO SISTEMA
 * ============================================================================ */

/* Guarda o estado interno do controle e da medicao de RPM */
typedef struct {
    bool fan_enabled;              /* Estado atual do comando (Optoacoplador 1) */
    bool has_last_capture;         /* Indica se ja houve ao menos uma borda capturada */
    uint32_t last_capture_tick;    /* Valor do contador do Timer na ultima borda */
    uint32_t last_pulse_tick_ms;   /* Instante em ms (HAL_GetTick) do ultimo pulso */
    float last_period_sec;         /* Periodo medido entre dois pulsos consecutivos (em segundos) */
} Fan_State_t;

/* Guarda os resultados lidos/calculados a cada ciclo de atualizacao */
typedef struct {
    float max_cell_temp_c;         /* Maior temperatura encontrada entre as 24 celulas */
    uint16_t hottest_cell_index;   /* Indice (0 a 23) da celula mais quente */
    bool fan_command_active;       /* 1 = Optoacoplador 1 em nivel alto (3,3 V), 0 = nivel baixo */
    bool mosfet_feedback_active;   /* 1 = Optoacoplador 2 indica corrente no MOSFET */
    bool actuation_mismatch;       /* 1 = comandou ligar (Opto 1), mas Opto 2 nao acusou corrente */
    float fan_freq_hz;             /* Frequencia do sinal de RPM lida no Optoacoplador 3 */
    float fan_rpm;                 /* Velocidade da ventoinha convertida em RPM */
} Fan_Status_t;

/* Variavel global do estado do controle (acessada no loop principal e no callback do Timer) */
static Fan_State_t g_fan_state = {0};

/* ============================================================================
 * FUNCOES AUXILIARES
 * ============================================================================ */

/* Escreve no Optoacoplador 1 (0 na maior parte do tempo; 1 quando >= 35 C) */
static void Fan_WriteOpto1(bool active)
{
    GPIO_PinState inactive_state = (OPTO1_ACTIVE_STATE == GPIO_PIN_SET)
                                       ? GPIO_PIN_RESET
                                       : GPIO_PIN_SET;
    GPIO_PinState output_state = active ? OPTO1_ACTIVE_STATE : inactive_state;
    HAL_GPIO_WritePin(OPTO1_CMD_PORT, OPTO1_CMD_PIN, output_state);
}

/* Inicializa o estado do modulo e garante que o Optoacoplador 1 comece em 0 */
static void Fan_Init(void)
{
    g_fan_state.fan_enabled = false;
    g_fan_state.has_last_capture = false;
    g_fan_state.last_capture_tick = 0U;
    g_fan_state.last_pulse_tick_ms = 0U;
    g_fan_state.last_period_sec = 0.0f;

    Fan_WriteOpto1(false);
}

/* Obtem as 24 temperaturas (4 x 6 celulas) na placa master.
 * Substitua este trecho pelo buffer/estrutura real recebido da SUB/slave. */
static void Fan_ReadCellTemperatures(float temps_c[FAN_NUM_CELLS])
{
    for (uint16_t i = 0U; i < FAN_NUM_CELLS; ++i) {
        temps_c[i] = 25.0f; /* Temperatura ambiente padrao de exemplo */
    }

    /* Exemplo: se alguma celula chegar a 35.0f, o Optoacoplador 1 sera ativado.
     * Ex.: temps_c[0] = 35.0f; */
}

/* Chamada automaticamente na interrupcao de Input Capture quando chega pulso no Optoacoplador 3 */
void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef *htim)
{
    if ((htim != NULL) && (htim->Instance == OPTO3_RPM_TIMER.Instance)) {
        uint32_t captured_tick = HAL_TIM_ReadCapturedValue(htim, OPTO3_RPM_CHANNEL);

        /* Na primeira borda apenas registramos o ponto inicial para medir o intervalo */
        if (!g_fan_state.has_last_capture) {
            g_fan_state.last_capture_tick = captured_tick;
            g_fan_state.has_last_capture = true;
            g_fan_state.last_pulse_tick_ms = HAL_GetTick();
            return;
        }

        /* Calcula quantos ticks passaram entre a borda anterior e a atual,
         * tratando corretamente caso o contador do Timer estoure (overflow/ARR). */
        uint32_t delta_ticks = 0U;
        if (captured_tick >= g_fan_state.last_capture_tick) {
            delta_ticks = captured_tick - g_fan_state.last_capture_tick;
        } else {
            uint32_t arr = htim->Init.Period;
            delta_ticks = (arr - g_fan_state.last_capture_tick) + captured_tick + 1U;
        }

        g_fan_state.last_capture_tick = captured_tick;
        g_fan_state.last_pulse_tick_ms = HAL_GetTick();

        /* Converte a diferenca de ticks em periodo (em segundos) */
        if (delta_ticks > 0U) {
            g_fan_state.last_period_sec = (float)delta_ticks / (float)FAN_RPM_TIMER_HZ;
        }
    }
}

/* Executa um ciclo completo de leitura, acionamento e conversao de sinais */
static Fan_Status_t Fan_Update(const float cell_temps_c[FAN_NUM_CELLS], uint32_t now_ms)
{
    Fan_Status_t status = {0};

    /* 1. Varre as 24 celulas e encontra a maior temperatura */
    float max_temp = cell_temps_c[0];
    uint16_t hottest_idx = 0U;

    for (uint16_t i = 1U; i < FAN_NUM_CELLS; ++i) {
        if (cell_temps_c[i] > max_temp) {
            max_temp = cell_temps_c[i];
            hottest_idx = i;
        }
    }

    status.max_cell_temp_c = max_temp;
    status.hottest_cell_index = hottest_idx;

    /* 2. Logica do Optoacoplador 1:
     *    - Fica em 0 na maior parte do tempo (temperatura ambiente / abaixo do limiar).
     *    - Vai para 1 (3,3 V) quando alguma celula atinge 35 C.
     *    - Usa histerese em 34 C para nao ficar chaveando rapido se a temperatura oscilar em 35 C. */
    if (!g_fan_state.fan_enabled) {
        if (max_temp >= FAN_TEMP_ON_C) {
            g_fan_state.fan_enabled = true;
        }
    } else {
        if (max_temp <= FAN_TEMP_OFF_C) {
            g_fan_state.fan_enabled = false;
        }
    }

    Fan_WriteOpto1(g_fan_state.fan_enabled);
    status.fan_command_active = g_fan_state.fan_enabled;

    /* 3. Logica do Optoacoplador 2 (feedback de corrente/alimentacao no MOSFET):
     *    Le o pino em 3,3 V que indica se ha passagem de corrente no lado de potencia. */
    GPIO_PinState raw_opto2 = HAL_GPIO_ReadPin(OPTO2_FB_PORT, OPTO2_FB_PIN);
    bool current_detected = (raw_opto2 == OPTO2_ACTIVE_STATE);

    status.mosfet_feedback_active = current_detected;
    status.actuation_mismatch = (g_fan_state.fan_enabled && !current_detected);

    /* 4. Logica do Optoacoplador 3 (conversao de frequencia em Hz para RPM):
     *    Se nao houve captura ainda, ou passou do tempo limite sem pulsos, RPM = 0.
     *    Caso contrario: Freq (Hz) = 1 / Periodo (s)
     *                    RPM = (Freq * 60) / pulsos_por_volta */
    if (!g_fan_state.has_last_capture ||
        ((now_ms - g_fan_state.last_pulse_tick_ms) > FAN_RPM_TIMEOUT_MS) ||
        (g_fan_state.last_period_sec <= 0.0f)) {
        status.fan_freq_hz = 0.0f;
        status.fan_rpm = 0.0f;
    } else {
        float freq_hz = 1.0f / g_fan_state.last_period_sec;
        float rpm = (freq_hz * 60.0f) / (float)FAN_PULSES_PER_REV;
        status.fan_freq_hz = freq_hz;
        status.fan_rpm = rpm;
    }

    /* 5. Optoacoplador 4 (controle PWM):
     *    Intencionalmente sem atuacao neste codigo (ja tratado em outro modulo;
     *    com o acionamento base, a ventoinha opera a 100% quando habilitada). */

    return status;
}

/* ============================================================================
 * FUNCAO PRINCIPAL (MAIN)
 * ============================================================================ */

int main(void)
{
    /* Inicializacao padrao da HAL e dos perifericos configurados no CubeMX */
    HAL_Init();
    /* SystemClock_Config(); */
    /* MX_GPIO_Init(); */
    /* MX_TIM2_Init(); */

    /* Inicializa a logica da ventoinha (Opto 1 comeca em 0) */
    Fan_Init();

    /* Inicia a captura por interrupcao do Optoacoplador 3 (RPM) */
    HAL_TIM_IC_Start_IT(&OPTO3_RPM_TIMER, OPTO3_RPM_CHANNEL);

    float cell_temps_c[FAN_NUM_CELLS] = {0};

    while (1)
    {
        /* 1. Atualiza as 24 temperaturas vindas da master (via SUB/slave) */
        Fan_ReadCellTemperatures(cell_temps_c);

        /* 2. Roda a logica dos Optos 1, 2 e 3 (Opto 4 intocado) */
        Fan_Status_t fan_status = Fan_Update(cell_temps_c, HAL_GetTick());

        /* Aqui voce pode usar os campos de `fan_status` onde precisar:
         * - fan_status.fan_command_active
         * - fan_status.mosfet_feedback_active
         * - fan_status.actuation_mismatch
         * - fan_status.fan_freq_hz
         * - fan_status.fan_rpm
         * - fan_status.max_cell_temp_c
         * - fan_status.hottest_cell_index */
        (void)fan_status;

        HAL_Delay(100); /* Ciclo de 100 ms */
    }
}
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* ============================================================================
 * BLOCO 1: SENSORES DE TEMPERATURA (MATRIZ 4x6) E EXTRACAO DE TMAX
 * ============================================================================ */
#define LINHAS 4u
#define COLUNAS 6u

/* Limites fisicos aceitaveis para leitura valida (°C) */
#define TEMP_MIN_VALIDA -20.0f
#define TEMP_MAX_VALIDA 85.0f

/* Valor sentinela quando nao ha temperatura valida */
#define TEMP_INVALIDA -999.0f

typedef struct {
    float tmax;
    bool falha_critica;
} ResultadoTemp;

static inline bool temperatura_valida(float valor) {
    /* Em IEEE 754, NaN e o unico valor diferente de si mesmo */
    if (valor != valor) {
        return false;
    }
    return (valor >= TEMP_MIN_VALIDA) && (valor <= TEMP_MAX_VALIDA);
}

ResultadoTemp obter_tmax_e_falha(const float matriz_temps[LINHAS][COLUNAS]) {
    ResultadoTemp res;
    res.tmax = TEMP_INVALIDA;
    res.falha_critica = true;

    if (matriz_temps == NULL) {
        return res;
    }

    bool tem_valida = false;
    float maior_temp = TEMP_MIN_VALIDA;

    for (size_t i = 0u; i < LINHAS; ++i) {
        for (size_t j = 0u; j < COLUNAS; ++j) {
            const float temp = matriz_temps[i][j];
            if (temperatura_valida(temp)) {
                if (!tem_valida || (temp > maior_temp)) {
                    maior_temp = temp;
                    tem_valida = true;
                }
            }
        }
    }

    if (!tem_valida) {
        res.tmax = TEMP_INVALIDA;
        res.falha_critica = true;
        return res;
    }

    res.tmax = maior_temp;
    res.falha_critica = false;
    return res;
}

/* ============================================================================
 * BLOCO 2: MALHA TERMICA COM DEGRAUS DE 5 °C E HISTERESE DE 3 °C
 * ============================================================================ */
#define NUM_DEGRAUS_TEMP 5
#define NUM_PATAMARES_PWM 6

static const float TEMP_DEGRAUS[NUM_DEGRAUS_TEMP] = {
    35.0f, 40.0f, 45.0f, 50.0f, 55.0f
};

static const float PWM_PATAMARES[NUM_PATAMARES_PWM] = {
    0.0f, 50.0f, 62.5f, 75.0f, 87.5f, 100.0f
};

#define HISTERESE_DESCIDA 3.0f

typedef struct {
    float pwm_base;
    int novo_degrau;
} ResultadoTermico;

ResultadoTermico calcular_pwm_termico(float tmax, int degrau_atual) {
    int degrau = degrau_atual;

    if (degrau < 0) {
        degrau = 0;
    } else if (degrau >= NUM_PATAMARES_PWM) {
        degrau = NUM_PATAMARES_PWM - 1;
    }

    /* Sobe de degrau ao atingir cada limiar de temperatura */
    while ((degrau < NUM_DEGRAUS_TEMP) && (tmax >= TEMP_DEGRAUS[degrau])) {
        degrau += 1;
    }

    /* Desce de degrau apenas apos cair abaixo de (limiar - 3 °C) */
    while ((degrau > 0) && (tmax < (TEMP_DEGRAUS[degrau - 1] - HISTERESE_DESCIDA))) {
        degrau -= 1;
    }

    ResultadoTermico res;
    res.pwm_base = PWM_PATAMARES[degrau];
    res.novo_degrau = degrau;
    return res;
}

/* ============================================================================
 * BLOCO 3: FEEDFORWARD DE CORRENTE (> 200 A), FILTRO (1,5 s) E COOLDOWN (15 s)
 * ============================================================================ */
#define CORRENTE_BOOST_A 200.0f
#define TEMPO_FILTRO_SUBIDA_S 1.5f
#define TEMPO_COOLDOWN_S 15.0f
#define PWM_BOOST 100.0f
#define EPSILON_TEMPO_S 1e-4f

typedef struct {
    bool boost_ativo;
    float tempo_alta_s;
    float tempo_cooldown_restante_s;
} EstadoBoost;

typedef struct {
    float pwm_boost;
    EstadoBoost estado;
} ResultadoBoost;

ResultadoBoost calcular_pwm_boost(float corrente_a, float dt, EstadoBoost estado_atual) {
    if (dt < 0.0f) {
        dt = 0.0f;
    }

    EstadoBoost st = estado_atual;
    const bool corrente_alta = (corrente_a > CORRENTE_BOOST_A);

    if (corrente_alta) {
        st.tempo_cooldown_restante_s = 0.0f;

        if (!st.boost_ativo) {
            st.tempo_alta_s += dt;
            if (st.tempo_alta_s >= (TEMPO_FILTRO_SUBIDA_S - EPSILON_TEMPO_S)) {
                st.boost_ativo = true;
                st.tempo_alta_s = 0.0f;
            }
        }
    } else {
        st.tempo_alta_s = 0.0f;

        if (st.boost_ativo) {
            if (st.tempo_cooldown_restante_s <= 0.0f) {
                st.tempo_cooldown_restante_s = TEMPO_COOLDOWN_S;
            } else {
                st.tempo_cooldown_restante_s -= dt;
                if (st.tempo_cooldown_restante_s <= EPSILON_TEMPO_S) {
                    st.tempo_cooldown_restante_s = 0.0f;
                    st.boost_ativo = false;
                }
            }
        }
    }

    ResultadoBoost res;
    res.pwm_boost = st.boost_ativo ? PWM_BOOST : 0.0f;
    res.estado = st;
    return res;
}

/* ============================================================================
 * BLOCO 4: COMPOSICAO FINAL DO PWM E RAMPA SUAVE (SOFT-START)
 * ============================================================================ */
#define PWM_MIN 0.0f
#define PWM_MAX 100.0f
#define TAXA_SUBIDA_PWM_POR_S 150.0f
#define TAXA_DESCIDA_PWM_POR_S 100.0f

float compor_pwm_com_rampa(
    float pwm_base,
    float pwm_boost,
    bool falha_critica,
    float pwm_atual,
    float dt
) {
    if (dt < 0.0f) {
        dt = 0.0f;
    }

    float pwm_alvo = 0.0f;
    if (falha_critica) {
        pwm_alvo = PWM_MAX;
    } else {
        pwm_alvo = (pwm_base >= pwm_boost) ? pwm_base : pwm_boost;
    }

    if (pwm_alvo < PWM_MIN) {
        pwm_alvo = PWM_MIN;
    } else if (pwm_alvo > PWM_MAX) {
        pwm_alvo = PWM_MAX;
    }

    float saida = pwm_atual;
    const float diferenca = pwm_alvo - saida;

    if (diferenca > 0.0f) {
        const float passo_maximo = TAXA_SUBIDA_PWM_POR_S * dt;
        saida = (diferenca > passo_maximo) ? (saida + passo_maximo) : pwm_alvo;
    } else if (diferenca < 0.0f) {
        const float passo_maximo = TAXA_DESCIDA_PWM_POR_S * dt;
        const float abs_dif = -diferenca;
        saida = (abs_dif > passo_maximo) ? (saida - passo_maximo) : pwm_alvo;
    }

    return saida;
}

/* ============================================================================
 * ORQUESTRADOR DO CICLO DE CONTROLE (PARA LOOP PERIODICO / RTOS)
 * ============================================================================ */
typedef struct {
    int degrau_atual;
    bool boost_ativo;
    float tempo_alta_s;
    float tempo_cooldown_restante_s;
    float pwm_atual;
} EstadoControlador;

typedef struct {
    float pwm_duty_pct;
    float tmax;
    bool falha_critica;
} SaidaCicloControle;

static inline void inicializar_estado_controlador(EstadoControlador *estado) {
    if (estado == NULL) {
        return;
    }
    estado->degrau_atual = 0;
    estado->boost_ativo = false;
    estado->tempo_alta_s = 0.0f;
    estado->tempo_cooldown_restante_s = 0.0f;
    estado->pwm_atual = 0.0f;
}

SaidaCicloControle executar_ciclo_controle(
    const float matriz_temps[LINHAS][COLUNAS],
    float corrente_a,
    float dt,
    EstadoControlador *estado
) {
    SaidaCicloControle saida;
    saida.pwm_duty_pct = PWM_MAX;
    saida.tmax = TEMP_INVALIDA;
    saida.falha_critica = true;

    if (estado == NULL) {
        return saida;
    }

    const ResultadoTemp res_temp = obter_tmax_e_falha(matriz_temps);

    const ResultadoTermico res_term = calcular_pwm_termico(res_temp.tmax, estado->degrau_atual);
    estado->degrau_atual = res_term.novo_degrau;

    EstadoBoost boost_in;
    boost_in.boost_ativo = estado->boost_ativo;
    boost_in.tempo_alta_s = estado->tempo_alta_s;
    boost_in.tempo_cooldown_restante_s = estado->tempo_cooldown_restante_s;

    const ResultadoBoost res_boost = calcular_pwm_boost(corrente_a, dt, boost_in);
    estado->boost_ativo = res_boost.estado.boost_ativo;
    estado->tempo_alta_s = res_boost.estado.tempo_alta_s;
    estado->tempo_cooldown_restante_s = res_boost.estado.tempo_cooldown_restante_s;

    const float novo_pwm = compor_pwm_com_rampa(
        res_term.pwm_base,
        res_boost.pwm_boost,
        res_temp.falha_critica,
        estado->pwm_atual,
        dt
    );
    estado->pwm_atual = novo_pwm;

    saida.pwm_duty_pct = novo_pwm;
    saida.tmax = res_temp.tmax;
    saida.falha_critica = res_temp.falha_critica;
    return saida;
}
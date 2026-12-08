/*
 * SENSOR_VEL.c
 *
 * Medición de período por vueltas completas con 3 barreras anti-ruido:
 *   1. Filtro de glitch por hardware del PCNT (~12 µs).
 *   2. Separación mínima entre pulsos (2000 µs -> límite físico 10 000 RPM con 3 PPR).
 *   3. Coherencia con la última vuelta (descarta picos dobles / rebotes ópticos).
 *
 * Al usar siempre vueltas completas, las 3 marcas en el eje no requieren
 * estar separadas exactamente a 120°.
 *
 * Adaptado para muestreo síncrono con el periodo Ts del ADC MCP3914:
 * - La ISR del PCNT solo registra marcas de tiempo en un buffer circular.
 * - VELOCIDAD_ACTUALIZAR() se ejecuta en el mismo instante Ts que las lecturas
 *   de corriente y voltaje, sin tareas adicionales ni bloqueos en el lazo FOC.
 */

#include "SENSOR_VEL.h"
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include "driver/pulse_cnt.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"

// ---------------- Ajustes del método ----------------
#define SENSOR_GLITCH_NS       12000        // Máximo del PCNT en ESP32 ≈ 12 787 ns
#define SENSOR_PERIODO_MIN_US  2000         // A 3600 RPM y 3 PPR el período es ~5555 µs
#define VEL_TIMEOUT_MS         2000         // 2 s sin vuelta completa -> 0 RPM
#define VEL_TIMEOUT_US         ((int64_t)VEL_TIMEOUT_MS * 1000LL)
#define RPM_A_RADS             0.10471976f  // 2 * pi / 60

#define RING_N     256
#define RING_MASK  (RING_N - 1)

static const char *TAG_VEL = "SENSOR_VEL";

static pcnt_unit_handle_t    s_pcnt = NULL;
static pcnt_channel_handle_t s_chan = NULL;

// ---------------- Datos escritos por la ISR ----------------
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
static int64_t  s_ring[RING_N];
static volatile uint32_t s_n = 0;
static volatile uint32_t s_rechazados = 0;
static uint32_t s_rech_seguidos = 0;

// ---------------- Estado del estimador ----------------
static portMUX_TYPE s_est_mux = portMUX_INITIALIZER_UNLOCKED;
static uint32_t s_n_ref = 0;
static int64_t  s_t_ref = 0;
static bool     s_ref_valida = false;
static uint64_t s_last_update_us = 0;

static uint32_t s_rpm_bits = 0;
static uint32_t s_rad_s_bits = 0;

static inline void store_float_atomic(uint32_t *dst, float value)
{
    uint32_t bits = 0;
    memcpy(&bits, &value, sizeof(bits));
    __atomic_store_n(dst, bits, __ATOMIC_RELEASE);
}

static inline float load_float_atomic(const uint32_t *src, int memorder)
{
    uint32_t bits = __atomic_load_n(src, memorder);
    float value = 0.0f;
    memcpy(&value, &bits, sizeof(value));
    return value;
}

/*
 * ISR del PCNT: solo aritmética entera (evita Coprocessor Exception).
 */
static bool IRAM_ATTR on_pulso(pcnt_unit_handle_t unit,
                               const pcnt_watch_event_data_t *edata,
                               void *ctx)
{
    (void)edata;
    (void)ctx;

    int64_t t = esp_timer_get_time();
    pcnt_unit_clear_count(unit);

    portENTER_CRITICAL_ISR(&s_mux);
    uint32_t n = s_n;
    bool valido;

    if (n == 0) {
        valido = true;
    } else {
        int64_t intervalo = t - s_ring[n & RING_MASK];
        int64_t minimo = SENSOR_PERIODO_MIN_US;

        // Barrera 3: no menor a la mitad del intervalo medio de la última vuelta
        // Requiere n > SENSOR_PPR para garantizar que s_ring[n - SENSOR_PPR] sea un pulso real.
        if (n > SENSOR_PPR) {
            int64_t medio = (s_ring[n & RING_MASK] -
                             s_ring[(n - SENSOR_PPR) & RING_MASK]) / SENSOR_PPR;
            if (medio / 2 > minimo) {
                minimo = medio / 2;
            }
        }

        if (intervalo >= minimo) {
            valido = true;
        } else if (s_rech_seguidos >= SENSOR_PPR && intervalo >= SENSOR_PERIODO_MIN_US) {
            valido = true; // Re-sincroniza tras un cambio brusco real
        } else {
            valido = false;
        }
    }

    if (valido) {
        s_n = n + 1;
        s_ring[(n + 1) & RING_MASK] = t;
        s_rech_seguidos = 0;
    } else {
        s_rechazados++;
        s_rech_seguidos++;
    }
    portEXIT_CRITICAL_ISR(&s_mux);

    return false;
}

esp_err_t VELOCIDAD_INICIAR(void)
{
    if (s_pcnt != NULL) {
        return ESP_OK;
    }

    pcnt_unit_config_t unit_config = {
        .high_limit = 100,
        .low_limit  = -100,
    };
    esp_err_t result = pcnt_new_unit(&unit_config, &s_pcnt);
    if (result != ESP_OK) {
        return result;
    }

    pcnt_chan_config_t chan_config = {
        .edge_gpio_num  = SENSOR_GPIO,
        .level_gpio_num = -1,
    };
    result = pcnt_new_channel(s_pcnt, &chan_config, &s_chan);
    if (result != ESP_OK) {
        pcnt_del_unit(s_pcnt);
        s_pcnt = NULL;
        return result;
    }

    // Cuenta en flanco de subida (cambio de superficie oscura a reflectante o viceversa)
    result = pcnt_channel_set_edge_action(s_chan,
                                          PCNT_CHANNEL_EDGE_ACTION_INCREASE,
                                          PCNT_CHANNEL_EDGE_ACTION_HOLD);
    if (result != ESP_OK) {
        goto fail;
    }

    // Barrera 1: filtro anti-glitch en hardware
    pcnt_glitch_filter_config_t filtro = { .max_glitch_ns = SENSOR_GLITCH_NS };
    result = pcnt_unit_set_glitch_filter(s_pcnt, &filtro);
    if (result != ESP_OK) {
        goto fail;
    }

    // Dispara interrupción en cada pulso válido que pasa el filtro
    result = pcnt_unit_add_watch_point(s_pcnt, 1);
    if (result != ESP_OK) {
        goto fail;
    }

    pcnt_event_callbacks_t cbs = { .on_reach = on_pulso };
    result = pcnt_unit_register_event_callbacks(s_pcnt, &cbs, NULL);
    if (result != ESP_OK) {
        goto fail;
    }

    result = pcnt_unit_enable(s_pcnt);
    if (result != ESP_OK) {
        goto fail;
    }

    result = pcnt_unit_clear_count(s_pcnt);
    if (result != ESP_OK) {
        pcnt_unit_disable(s_pcnt);
        goto fail;
    }

    result = pcnt_unit_start(s_pcnt);
    if (result != ESP_OK) {
        pcnt_unit_disable(s_pcnt);
        goto fail;
    }

    ESP_LOGI(TAG_VEL, "Sensor IR listo -> GPIO %d | %d PPR | muestreo síncrono con Ts",
             SENSOR_GPIO, SENSOR_PPR);
    return ESP_OK;

fail:
    if (s_chan != NULL) {
        pcnt_del_channel(s_chan);
        s_chan = NULL;
    }
    if (s_pcnt != NULL) {
        pcnt_del_unit(s_pcnt);
        s_pcnt = NULL;
    }
    return result;
}

void VELOCIDAD_ACTUALIZAR(uint64_t timestamp_us, vel_muestra_t *muestra)
{
    const int64_t ahora = (int64_t)timestamp_us;
    vel_muestra_t m = {
        .t_s          = (double)ahora * 1e-6,
        .rpm          = 0.0f,
        .rad_s        = 0.0f,
        .vuelta_nueva = false,
    };

    portENTER_CRITICAL(&s_est_mux);
    const float rpm_anterior = load_float_atomic(&s_rpm_bits, __ATOMIC_RELAXED);

    uint32_t n = 0;
    uint32_t usar = 0;
    int64_t t_ultimo = 0;
    int64_t t_fin = 0;
    int64_t t_ini_sync = 0;
    bool need_resync = false;

    // Captura atómica mínima del ring buffer escrito por la ISR del PCNT
    portENTER_CRITICAL(&s_mux);
    n = s_n;
    if (n > 0) {
        t_ultimo = s_ring[n & RING_MASK];
        if (!s_ref_valida) {
            need_resync = true;
        } else {
            uint32_t nuevos = n - s_n_ref;
            if (nuevos >= RING_N) {
                need_resync = true;
            } else {
                usar = nuevos - (nuevos % SENSOR_PPR); // Solo vueltas completas
                if (usar >= SENSOR_PPR) {
                    t_fin = s_ring[(s_n_ref + usar) & RING_MASK];
                }
            }
        }
        if (need_resync && n > SENSOR_PPR) {
            t_ini_sync = s_ring[(n - SENSOR_PPR) & RING_MASK];
        }
    }
    portEXIT_CRITICAL(&s_mux);

    if (n == 0) {
        store_float_atomic(&s_rpm_bits, 0.0f);
        store_float_atomic(&s_rad_s_bits, 0.0f);
        s_last_update_us = timestamp_us;
        portEXIT_CRITICAL(&s_est_mux);
        if (muestra != NULL) {
            *muestra = m;
        }
        return;
    }

    if (need_resync) {
        const int64_t espera_us = ahora - t_ultimo;
        if (espera_us >= VEL_TIMEOUT_US) {
            s_ref_valida = false;
            m.rpm   = 0.0f;
            m.rad_s = 0.0f;
        } else {
            s_n_ref = n;
            s_t_ref = t_ultimo;
            s_ref_valida = true;

            // Si el eje ya venía girando de forma continua antes de iniciar/reanudar,
            // aprovecha la última vuelta completa reciente almacenada en el ring buffer.
            if (n > SENSOR_PPR) {
                const int64_t dt_us = t_ultimo - t_ini_sync;
                if (dt_us > 0 && dt_us < VEL_TIMEOUT_US) {
                    float rpm = 60.0e6f / (float)dt_us;
                    if (espera_us > 0 && (rpm * (float)espera_us) > 60.0e6f) {
                        rpm = 60.0e6f / (float)espera_us;
                    }
                    m.rpm          = rpm;
                    m.rad_s        = rpm * RPM_A_RADS;
                    m.vuelta_nueva = true;
                }
            }
        }
    } else if (usar >= SENSOR_PPR) {
        const int64_t dt_us = t_fin - s_t_ref;
        s_n_ref += usar;
        s_t_ref  = t_fin;

        if (dt_us <= 0) {
            m.rpm   = rpm_anterior;
            m.rad_s = rpm_anterior * RPM_A_RADS;
        } else {
            const float vueltas = (float)usar / (float)SENSOR_PPR;
            m.rpm          = vueltas * 60.0e6f / (float)dt_us;
            m.rad_s        = m.rpm * RPM_A_RADS;
            m.vuelta_nueva = true;
        }
    } else {
        // Camino rápido (sin vuelta nueva en este Ts): solo aritmética ligera
        const int64_t espera_us = ahora - s_t_ref;
        if (espera_us >= VEL_TIMEOUT_US) {
            s_ref_valida = false;
            m.rpm   = 0.0f;
            m.rad_s = 0.0f;
        } else if (espera_us > 0 && rpm_anterior > 0.0f &&
                   (rpm_anterior * (float)espera_us) > 60.0e6f) {
            m.rpm   = 60.0e6f / (float)espera_us;
            m.rad_s = m.rpm * RPM_A_RADS;
        } else {
            m.rpm   = rpm_anterior;
            m.rad_s = rpm_anterior * RPM_A_RADS;
        }
    }

    store_float_atomic(&s_rpm_bits, m.rpm);
    store_float_atomic(&s_rad_s_bits, m.rad_s);
    s_last_update_us = timestamp_us;
    portEXIT_CRITICAL(&s_est_mux);

    if (muestra != NULL) {
        *muestra = m;
    }
}

float VELOCIDAD_GET_RPM(void)
{
    return load_float_atomic(&s_rpm_bits, __ATOMIC_ACQUIRE);
}

float VELOCIDAD_GET_RAD_S(void)
{
    return load_float_atomic(&s_rad_s_bits, __ATOMIC_ACQUIRE);
}

uint32_t VELOCIDAD_GET_RECHAZADOS(void)
{
    return __atomic_load_n(&s_rechazados, __ATOMIC_ACQUIRE);
}

uint64_t VELOCIDAD_GET_LAST_UPDATE_US(void)
{
    portENTER_CRITICAL(&s_est_mux);
    uint64_t last_us = s_last_update_us;
    portEXIT_CRITICAL(&s_est_mux);
    return last_us;
}

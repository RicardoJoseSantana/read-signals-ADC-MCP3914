#include "driver/spi_master.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_timer.h"
#include <strings.h>
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#include "ADC.h"
#include "SENSOR_VEL.h"
#include "UART.h"

//Para el SPI ADC-MCP3914 //3.3V en AVCC y DVCC, GND en AVGND y DGND
#define PIN_RESET 16 //16-32
#define PIN_DRDY     17 //17-33 //Data Ready (Datos Listos)

#define PIN_NUM_CS   5  //5-25 //CS (Chip Select): Se usa para "activar" el dispositivo con el que queremos hablar.
#define PIN_NUM_CLK  18 //18-26 //SCK (Serial Clock): El pulso que marca el ritmo de la transferencia.
#define PIN_NUM_MISO 19 //19-27 //(Master In Slave Out): El periférico envía datos al ESP32. SDO
#define PIN_NUM_MOSI 23 //23-14 //(Master Out Slave In): El ESP32 envía datos al periférico. SDI

spi_device_handle_t spi;
static const char *TAG = "MCP3914";

//>>> mapa de registros del MCP3914  >>>>>>
#define CHANEL0     0x00
#define CHANEL1     0x01
#define CHANEL2     0x02
#define CHANEL3     0x03
#define CHANEL4     0x04
#define CHANEL5     0x05
#define CHANEL6     0x06
#define CHANEL7     0x07
#define MOD         0x08
#define PHASE0      0x09
#define PHASE1      0x0A
#define GAIN        0x0B
#define STATUSCOM   0x0C
#define CONFIG0     0x0D
#define CONFIG1     0x0E
#define OFFCAL_CH0  0x0F
#define GAINCAL_CH0 0x10
#define OFFCAL_CH1  0x11
#define GAINCAL_CH1 0x12
#define OFFCAL_CH2  0x13
#define GAINCAL_CH2 0x14
#define OFFCAL_CH3  0x15
#define GAINCAL_CH3 0x16
#define OFFCAL_CH4  0x17
#define GAINCAL_CH4 0x18
#define OFFCAL_CH5  0x19
#define GAINCAL_CH5 0x1A
#define OFFCAL_CH6  0x1B
#define GAINCAL_CH6 0x1C
#define OFFCAL_CH7  0x1D
#define GAINCAL_CH7 0x1E
#define LOCK_CRC    0x1F

// Arreglo con nombres de registros (para imprimir)
const char *reg_names[] = {"CHANEL0", "CHANEL1", "CHANEL2", "CHANEL3","CHANEL4", "CHANEL5", "CHANEL6", "CHANEL7", 
    "MOD", "PHASE0", "PHASE1","GAIN","STATUSCOM", "CONFIG0", "CONFIG1","OFFCAL_CH0", "GAINCAL_CH0","OFFCAL_CH1", 
    "GAINCAL_CH1","OFFCAL_CH2", "GAINCAL_CH2","OFFCAL_CH3", "GAINCAL_CH3","OFFCAL_CH4", "GAINCAL_CH4","OFFCAL_CH5", 
    "GAINCAL_CH5","OFFCAL_CH6", "GAINCAL_CH6","OFFCAL_CH7", "GAINCAL_CH7","LOCK_CRC"};
// Arreglo con direcciones
uint8_t reg_addr[] = {CHANEL0, CHANEL1, CHANEL2, CHANEL3,CHANEL4, CHANEL5, CHANEL6, CHANEL7,MOD, PHASE0, PHASE1, 
    GAIN,STATUSCOM, CONFIG0, CONFIG1,OFFCAL_CH0, GAINCAL_CH0,OFFCAL_CH1, GAINCAL_CH1,OFFCAL_CH2, GAINCAL_CH2,OFFCAL_CH3, GAINCAL_CH3, OFFCAL_CH4, GAINCAL_CH4,OFFCAL_CH5, GAINCAL_CH5,OFFCAL_CH6, GAINCAL_CH6,OFFCAL_CH7, GAINCAL_CH7,LOCK_CRC};

#define MCP_MCLK_HZ 8000000.0 // Cristal de 8 MHz; CONFIG1.CLKEXT=0
#define MCP_DMCLK_DIVIDER 4.0 // DMCLK = AMCLK / 4
#define MCP_OSR_CONFIG_CODE 3U // 0=32, 1=64, ... 7=4096; código del campo CONFIG0.OSR
#define MCP_OSR (1U << (MCP_OSR_CONFIG_CODE + 5U))
#define MCP_GAIN_VALUE 0x000000UL
#define MCP_STATUSCOM_VALUE 0x9900FEUL // READ=10 (lectura continua por tipo), DR_LINK=1, datos de 24 bits
#define MCP_CONFIG0_VALUE (0x380050UL | ((uint32_t)MCP_OSR_CONFIG_CODE << 13U))
#define MCP_CONFIG1_VALUE 0x001100UL //001100, completos CH1,2,3,5,6,7. 00700 Solo CH3 y CH7 activos
#define MCP_CHANNEL_REGISTER_COUNT 8U
#define MCP_BURST_BYTES (1U + 3U * MCP_CHANNEL_REGISTER_COUNT)
#define MCP_TS_US (1000000.0 * MCP_DMCLK_DIVIDER * MCP_OSR / MCP_MCLK_HZ)
#define MCP_PHASE_ALIGNMENT_SAMPLES 8U // ~1.024 ms at the current Ts
#define MCP_CURRENT_PHASE_CHANNEL CHANEL6 // Test trace leads CH7; CH7 is reference
#define MCP_STARTUP_SETTLING_US \
    ((uint64_t)(1000.0 + (3000000.0 * MCP_OSR * MCP_DMCLK_DIVIDER / \
                           MCP_MCLK_HZ) + 0.999))

#if MCP_OSR_CONFIG_CODE > 7U
#error "MCP_OSR_CONFIG_CODE must be in the range 0..7"
#endif

static TaskHandle_t acquisition_task_handle;
static SemaphoreHandle_t acquisition_mutex;
static volatile bool acquisition_active;
static bool mcp_configured;
static uint64_t sample_sequence;
static uint64_t last_overrun_log_us;
static uint64_t last_telemetry_log_us;
static uint64_t last_drdy_timestamp_us;
static uint64_t mcp_ready_at_us;
static portMUX_TYPE sample_lock = portMUX_INITIALIZER_UNLOCKED;
static mcp3914_sample_t latest_sample;
static mcp3914_sample_callback_t sample_callback;
static const uint8_t phase_aligned_channels[] = {
    MCP_CURRENT_PHASE_CHANNEL, CHANEL3, CHANEL2, CHANEL1
};
#define PHASE_ALIGNED_CHANNEL_COUNT \
    (sizeof(phase_aligned_channels) / sizeof(phase_aligned_channels[0]))
static int32_t phase_alignment_history[MCP_PHASE_ALIGNMENT_SAMPLES]
                                      [PHASE_ALIGNED_CHANNEL_COUNT];
static size_t phase_alignment_fill;
static size_t phase_alignment_index;
static const uint8_t telemetry_channels[] = {
    CHANEL7, CHANEL6, CHANEL5, CHANEL3, CHANEL2, CHANEL1
};
#define UART_STREAM_CHANNEL_COUNT \
    (sizeof(telemetry_channels) / sizeof(telemetry_channels[0]))
#define UART_STREAM_DECIMATION 8U

static esp_err_t mcp_read_reg(uint8_t reg, uint32_t *value);

static void reset_phase_alignment(void)
{
    phase_alignment_fill = 0;
    phase_alignment_index = 0;
}

static bool align_phase_channels(int32_t channels[MCP_CHANNEL_REGISTER_COUNT])
{
    int32_t current_values[PHASE_ALIGNED_CHANNEL_COUNT];
    for (size_t i = 0; i < PHASE_ALIGNED_CHANNEL_COUNT; i++) {
        current_values[i] = channels[phase_aligned_channels[i]];
    }

    if (phase_alignment_fill < MCP_PHASE_ALIGNMENT_SAMPLES) {
        for (size_t i = 0; i < PHASE_ALIGNED_CHANNEL_COUNT; i++) {
            phase_alignment_history[phase_alignment_fill][i] = current_values[i];
        }
        phase_alignment_fill++;
        return false;
    }

    for (size_t i = 0; i < PHASE_ALIGNED_CHANNEL_COUNT; i++) {
        channels[phase_aligned_channels[i]] =
            phase_alignment_history[phase_alignment_index][i];
        phase_alignment_history[phase_alignment_index][i] = current_values[i];
    }
    phase_alignment_index =
        (phase_alignment_index + 1U) % MCP_PHASE_ALIGNMENT_SAMPLES;
    return true;
}

static esp_err_t CONFIGURACION_SPI(void)
{
    spi_bus_config_t buscfg = {
        .miso_io_num = PIN_NUM_MISO,
        .mosi_io_num = PIN_NUM_MOSI,
        .sclk_io_num = PIN_NUM_CLK,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = 0,
    };

    spi_device_interface_config_t devcfg = {
        .clock_speed_hz = 8 * 1000 * 1000, // 8 MHz
        .mode = 0,                          // SPI mode 0
        .spics_io_num = PIN_NUM_CS,
        .queue_size = 7,
        .cs_ena_pretrans = 2,                // Mantiene CS bajo 2 ciclos antes de empezar
        .cs_ena_posttrans = 2,               // Mantiene CS bajo 2 ciclos después de terminar
        .input_delay_ns = 50,                // Margen para lecturas MISO estables
    };
    gpio_config_t io_conf1 = {
        .pin_bit_mask = (1ULL << PIN_RESET),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE
    };
    esp_err_t result = gpio_config(&io_conf1);
    if (result != ESP_OK) {
        return result;
    }

    result = spi_bus_initialize(SPI2_HOST, &buscfg, SPI_DMA_CH_AUTO);
    if (result != ESP_OK) {
        return result;
    }

    result = spi_bus_add_device(SPI2_HOST, &devcfg, &spi);
    if (result != ESP_OK) {
        spi_bus_free(SPI2_HOST);
        return result;
    }

    ESP_LOGI(TAG, "SPI inicializado");

    result = gpio_set_level(PIN_RESET, 0);
    if (result != ESP_OK) {
        return result;
    }
    vTaskDelay(pdMS_TO_TICKS(100));
    result = gpio_set_level(PIN_RESET, 1);
    if (result != ESP_OK) {
        return result;
    }
    vTaskDelay(pdMS_TO_TICKS(100));
    return ESP_OK;
}

static esp_err_t mcp_write_reg(uint8_t reg, uint32_t data)
{
    if (spi == NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    uint8_t tx[5] = {0};
    uint8_t bytes = 3; // default 24 bits
    // MOD es de 32 bits
    if (reg == MOD) {bytes = 4;}
    // Formato BYTE DE COMANDO: 01 | ADDR | W
    tx[0] = (0x40) | (reg << 1) | 0x00; //Ordena el formato del byte de comando a enviar al MCP3914 (Direccion dispositivo, direccion de registro, W/R)
    // Cargar datos dinámicamente
    for (int i = 0; i < bytes; i++) {
        tx[bytes - i] = (data >> (8 * i)) & 0xFF;   //Carga los datos a escribir del registro
    }

    spi_transaction_t t = {
        .length = (1 + bytes) * 8, // comando + datos (1Byte de comando, 3o4 de datos)
        .tx_buffer = tx,
    };
    return spi_device_transmit(spi, &t);
}

static esp_err_t mcp_read_reg(uint8_t reg, uint32_t *value)
{
    if (spi == NULL || value == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    uint8_t tx[5] = {0};
    uint8_t rx[5] = {0};
    uint8_t bytes = 3; // default 24 bits
    // MOD es de 32 bits
    if (reg == MOD) {bytes = 4;}
    // Formato BYTE DE COMANDO: 01 | ADDR | R
    tx[0] = (0x40) | (reg << 1) | 0x01; //Ordena el formato del byte de comando a enviar al MCP3914 (Direccion dispositivo, direccion de registro, W/R)

    spi_transaction_t t = {
        .length = (1 + bytes) * 8,  // comando + datos (1Byte de comando, 3o4 de datos)
        .tx_buffer = tx,
        .rx_buffer = rx,
    };
    
    esp_err_t result = spi_device_transmit(spi, &t);
    if (result != ESP_OK) {
        return result;
    }

    *value = 0;
    for (int i = 0; i < bytes; i++) {
        *value = (*value << 8) | rx[i + 1];
    }
    return ESP_OK;
}

static esp_err_t mcp_write_and_verify(uint8_t reg, uint32_t expected,
                                      uint32_t mask)
{
    uint32_t actual = 0;
    esp_err_t result = mcp_write_reg(reg, expected);
    if (result != ESP_OK) {
        return result;
    }

    result = mcp_read_reg(reg, &actual);
    if (result != ESP_OK) {
        return result;
    }
    if ((actual & mask) != (expected & mask)) {
        ESP_LOGE(TAG, "Registro 0x%02X: esperado 0x%06lX, leído 0x%06lX",
                 reg, (unsigned long)(expected & mask),
                 (unsigned long)(actual & mask));
        return ESP_ERR_INVALID_RESPONSE;
    }
    return ESP_OK;
}

static void clear_latest_sample(void)
{
    taskENTER_CRITICAL(&sample_lock);
    latest_sample = (mcp3914_sample_t){0};
    last_drdy_timestamp_us = 0;
    taskEXIT_CRITICAL(&sample_lock);
}

static esp_err_t mcp_apply_configuration(void)
{
    mcp_configured = false;
    esp_err_t result = mcp_write_and_verify(GAIN, MCP_GAIN_VALUE, 0xFFFFFFUL);
    if (result == ESP_OK) {
        result = mcp_write_and_verify(STATUSCOM, MCP_STATUSCOM_VALUE,
                                     0xFFFF00UL);
    }
    if (result == ESP_OK) {
        result = mcp_write_and_verify(CONFIG0, MCP_CONFIG0_VALUE, 0xFFFFFFUL);
    }
    if (result == ESP_OK) {
        result = mcp_write_and_verify(CONFIG1, MCP_CONFIG1_VALUE, 0xFFFFFFUL);
    }
    if (result == ESP_OK) {
        mcp_configured = true;
        mcp_ready_at_us = (uint64_t)esp_timer_get_time() +
                          MCP_STARTUP_SETTLING_US;
        clear_latest_sample();
        ESP_LOGI(TAG, "Configuración verificada: 6 canales, DRCLK=%.1f Hz",
                 MCP_MCLK_HZ / (MCP_DMCLK_DIVIDER * MCP_OSR));
    }
    return result;
}

static void IRAM_ATTR drdy_isr_handler(void *arg)
{
    const uint64_t timestamp_us = (uint64_t)esp_timer_get_time();
    portENTER_CRITICAL_ISR(&sample_lock);
    last_drdy_timestamp_us = timestamp_us;
    portEXIT_CRITICAL_ISR(&sample_lock);

    BaseType_t higher_priority_task_woken = pdFALSE;
    vTaskNotifyGiveFromISR((TaskHandle_t)arg, &higher_priority_task_woken);
    if (higher_priority_task_woken == pdTRUE) {
        portYIELD_FROM_ISR();
    }
}

static esp_err_t CONFIGURACION_DRDY(TaskHandle_t task_handle)
{
    gpio_config_t io_conf = {
        .pin_bit_mask = (1ULL << PIN_DRDY),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE
    };
    esp_err_t result = gpio_config(&io_conf);
    if (result != ESP_OK) {
        return result;
    }

    result = gpio_install_isr_service(0);
    if (result == ESP_ERR_INVALID_STATE) {
        result = ESP_OK;
    }
    if (result != ESP_OK) {
        return result;
    }
    result = gpio_isr_handler_add(PIN_DRDY, drdy_isr_handler, task_handle);
    if (result != ESP_OK) {
        return result;
    }
    result = gpio_set_intr_type(PIN_DRDY, GPIO_INTR_NEGEDGE);
    if (result != ESP_OK) {
        return result;
    }
    return gpio_intr_disable(PIN_DRDY);
}

static esp_err_t mcp_reset(void)
{
    mcp_configured = false;
    clear_latest_sample();
    esp_err_t result = gpio_set_level(PIN_RESET, 0);
    if (result != ESP_OK) {
        return result;
    }
    vTaskDelay(pdMS_TO_TICKS(100));
    result = gpio_set_level(PIN_RESET, 1);
    if (result != ESP_OK) {
        return result;
    }
    vTaskDelay(pdMS_TO_TICKS(10));
    return ESP_OK;
}

static int32_t decode_channel_sample(const uint8_t *bytes)
{
    uint32_t raw = ((uint32_t)bytes[0] << 16) |
                   ((uint32_t)bytes[1] << 8) |
                   (uint32_t)bytes[2];
    if ((raw & 0x800000U) != 0U) {
        raw |= 0xFF000000U;
    }
    return (int32_t)raw;
}

static esp_err_t mcp_read_all_channels_burst(int32_t channels[8])
{
    if (spi == NULL || channels == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    uint8_t tx[MCP_BURST_BYTES] = {0};
    uint8_t rx[MCP_BURST_BYTES] = {0};
    tx[0] = (uint8_t)(0x40U | (CHANEL0 << 1) | 0x01U);

    spi_transaction_t transaction = {
        .length = sizeof(tx) * 8U,
        .tx_buffer = tx,
        .rx_buffer = rx,
    };
    esp_err_t result = spi_device_transmit(spi, &transaction);
    if (result != ESP_OK) {
        return result;
    }

    for (size_t channel = 0; channel < MCP_CHANNEL_REGISTER_COUNT; channel++) {
        channels[channel] = decode_channel_sample(&rx[1U + 3U * channel]);
    }
    return ESP_OK;
}

static esp_err_t set_acquisition_active(bool active)
{
    if (acquisition_mutex == NULL ||
        xSemaphoreTake(acquisition_mutex, portMAX_DELAY) != pdTRUE) {
        return ESP_ERR_INVALID_STATE;
    }

    if (active && !mcp_configured) {
        xSemaphoreGive(acquisition_mutex);
        return ESP_ERR_INVALID_STATE;
    }
    if (active == acquisition_active) {
        xSemaphoreGive(acquisition_mutex);
        return ESP_OK;
    }

    if (!active) {
        acquisition_active = false;
        reset_phase_alignment();
        esp_err_t result = gpio_intr_disable(PIN_DRDY);
        xSemaphoreGive(acquisition_mutex);
        return result;
    }

    const uint64_t now_us = (uint64_t)esp_timer_get_time();
    if (now_us < mcp_ready_at_us) {
        const uint64_t wait_ms =
            (mcp_ready_at_us - now_us + 999U) / 1000U;
        TickType_t wait_ticks = pdMS_TO_TICKS((uint32_t)wait_ms);
        if (wait_ticks == 0) {
            wait_ticks = 1;
        }
        vTaskDelay(wait_ticks);
    }

    (void)ulTaskNotifyValueClear(acquisition_task_handle, UINT32_MAX);
    (void)xTaskNotifyStateClear(acquisition_task_handle);
    reset_phase_alignment();
    taskENTER_CRITICAL(&sample_lock);
    last_drdy_timestamp_us = 0;
    taskEXIT_CRITICAL(&sample_lock);
    acquisition_active = true;
    esp_err_t result = gpio_intr_enable(PIN_DRDY);
    if (result != ESP_OK) {
        acquisition_active = false;
    }
    xSemaphoreGive(acquisition_mutex);
    return result;
}

bool mcp3914_get_latest_sample(mcp3914_sample_t *sample)
{
    if (sample == NULL) {
        return false;
    }

    taskENTER_CRITICAL(&sample_lock);
    *sample = latest_sample;
    taskEXIT_CRITICAL(&sample_lock);
    return sample->sequence != 0;
}

void mcp3914_set_sample_callback(mcp3914_sample_callback_t callback)
{
    taskENTER_CRITICAL(&sample_lock);
    sample_callback = callback;
    taskEXIT_CRITICAL(&sample_lock);
}

float mcp3914_raw_to_millivolts(int32_t raw)
{
    return ((float)raw / 8388608.0f) * (1200.0f / 1.5f);
}

static void procesar_comando_uart(const char *command)
{
    if (strcasecmp(command, "WRITE") == 0)
    {
        if (xSemaphoreTake(acquisition_mutex, portMAX_DELAY) != pdTRUE) {
            ESP_LOGE(TAG, "No se pudo bloquear la adquisición para WRITE.");
            return;
        }
        if (acquisition_active) {
            xSemaphoreGive(acquisition_mutex);
            ESP_LOGW(TAG, "Envía STOP antes de reconfigurar el ADC.");
            return;
        }
        ESP_LOGI(TAG, "Escribiendo configuración del MCP3914.");
        esp_err_t result = mcp_apply_configuration();
        xSemaphoreGive(acquisition_mutex);
        if (result != ESP_OK) {
            ESP_LOGE(TAG, "Falló la configuración/verificación del ADC: %s",
                     esp_err_to_name(result));
        }
    }
    else if (strcasecmp(command, "READ") == 0)
    {
        if (acquisition_active) {
            ESP_LOGW(TAG, "Envía STOP antes de leer el mapa de registros.");
            return;
        }
        ESP_LOGI(TAG, "Leyendo registros del MCP3914.");
        for (size_t i = 0; i < sizeof(reg_addr) / sizeof(reg_addr[0]); i++) {
            uint32_t value = 0;
            esp_err_t result = mcp_read_reg(reg_addr[i], &value);
            if (result != ESP_OK) {
                ESP_LOGE(TAG, "Falló lectura de %s: %s", reg_names[i],
                         esp_err_to_name(result));
                break;
            }
            ESP_LOGI(TAG, "Registro %s (0x%02X): 0x%06lX",
                     reg_names[i], reg_addr[i], (unsigned long)value);
            vTaskDelay(pdMS_TO_TICKS(50));
        }
    }
    else if (strcasecmp(command, "RESET") == 0)
    {
        if (xSemaphoreTake(acquisition_mutex, portMAX_DELAY) != pdTRUE) {
            ESP_LOGE(TAG, "No se pudo bloquear la adquisición para RESET.");
            return;
        }
        if (acquisition_active) {
            xSemaphoreGive(acquisition_mutex);
            ESP_LOGW(TAG, "Envía STOP antes de reiniciar el ADC.");
            return;
        }
        ESP_LOGI(TAG, "Restableciendo el MCP3914.");
        esp_err_t result = mcp_reset();
        if (result == ESP_OK) {
            result = mcp_apply_configuration();
        }
        xSemaphoreGive(acquisition_mutex);
        if (result != ESP_OK) {
            ESP_LOGE(TAG, "Falló RESET/configuración del ADC: %s",
                     esp_err_to_name(result));
        }
    }
    else if (strcasecmp(command, "START") == 0)
    {
        esp_err_t result = set_acquisition_active(true);
        if (result == ESP_OK) {
            ESP_LOGI(TAG, "Adquisición iniciada; Ts=%.1f us", MCP_TS_US);
        } else {
            ESP_LOGE(TAG, "No se pudo iniciar la adquisición: %s",
                     esp_err_to_name(result));
        }
    }
    else if (strcasecmp(command, "STOP") == 0)
    {
        esp_err_t result = set_acquisition_active(false);
        if (result == ESP_OK) {
            ESP_LOGI(TAG, "Adquisición detenida.");
        } else {
            ESP_LOGE(TAG, "No se pudo detener la adquisición: %s",
                     esp_err_to_name(result));
        }
    }
    else if (strcasecmp(command, "STREAM ON") == 0)
    {
        esp_err_t result = uart_comm_set_stream_enabled(true);
        if (result == ESP_OK) {
            ESP_LOGI(TAG, "Telemetría UART activada.");
        } else {
            ESP_LOGE(TAG, "No se pudo activar la telemetría: %s",
                     esp_err_to_name(result));
        }
    }
    else if (strcasecmp(command, "STREAM OFF") == 0)
    {
        esp_err_t result = uart_comm_set_stream_enabled(false);
        if (result == ESP_OK) {
            ESP_LOGI(TAG, "Telemetría UART desactivada.");
        } else {
            ESP_LOGE(TAG, "No se pudo desactivar la telemetría: %s",
                     esp_err_to_name(result));
        }
    }
    else if (strcasecmp(command, "VEL") == 0)
    {
        ESP_LOGI(TAG, "Velocidad: %.2f RPM | %.3f rad/s | rechazados=%lu",
                 VELOCIDAD_GET_RPM(), VELOCIDAD_GET_RAD_S(),
                 (unsigned long)VELOCIDAD_GET_RECHAZADOS());
    }
    else {
        ESP_LOGW(TAG, "Comando UART inválido: %s", command);
    }
}

void read_task(void *arg)
{
    (void)arg;
    uint32_t telemetry_counter = 0;
    uint64_t missed_samples = 0;
    uint64_t last_processed_timestamp_us = 0;
    uint32_t telemetry_dropped = 0;

    while (true) {
        uint32_t pending_events = ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        if (pending_events == 0) {
            continue;
        }

        if (xSemaphoreTake(acquisition_mutex, portMAX_DELAY) != pdTRUE) {
            continue;
        }
        if (!acquisition_active) {
            xSemaphoreGive(acquisition_mutex);
            continue;
        }

        taskENTER_CRITICAL(&sample_lock);
        const uint64_t event_time_us = last_drdy_timestamp_us;
        taskEXIT_CRITICAL(&sample_lock);
        if (event_time_us == 0 ||
            event_time_us <= last_processed_timestamp_us) {
            xSemaphoreGive(acquisition_mutex);
            continue;
        }

        if (pending_events > 1) {
            missed_samples += pending_events - 1;
            reset_phase_alignment();
            if (event_time_us - last_overrun_log_us >= 1000000U) {
                ESP_LOGW(TAG, "DRDY acumulados; muestras no recuperables=%llu",
                         (unsigned long long)missed_samples);
                last_overrun_log_us = event_time_us;
            }
        }

        int32_t channel_raw[MCP_CHANNEL_REGISTER_COUNT];
        esp_err_t result = mcp_read_all_channels_burst(channel_raw);
        if (result != ESP_OK) {
            xSemaphoreGive(acquisition_mutex);
            ESP_LOGE(TAG, "Lectura SPI en ráfaga falló: %s",
                     esp_err_to_name(result));
            (void)set_acquisition_active(false);
            continue;
        }
        last_processed_timestamp_us = event_time_us;
        sample_sequence += pending_events;
        if (!align_phase_channels(channel_raw)) {
            xSemaphoreGive(acquisition_mutex);
            continue;
        }

        vel_muestra_t vel_sample = {0};
        VELOCIDAD_ACTUALIZAR(event_time_us, &vel_sample);

        mcp3914_sample_t sample = {
            .sequence = sample_sequence,
            .timestamp_us = event_time_us,
            .current_raw = {
                channel_raw[CHANEL7],
                channel_raw[CHANEL6],
                channel_raw[CHANEL5],
            },
            .voltage_raw = {
                channel_raw[CHANEL3],
                channel_raw[CHANEL2],
                channel_raw[CHANEL1],
            },
            .speed_rpm = vel_sample.rpm,
            .speed_rad_s = vel_sample.rad_s,
            .speed_new_rev = vel_sample.vuelta_nueva,
        };

        taskENTER_CRITICAL(&sample_lock);
        latest_sample = sample;
        mcp3914_sample_callback_t callback = sample_callback;
        taskEXIT_CRITICAL(&sample_lock);
        if (callback != NULL) {
            callback(&sample);
        }
        xSemaphoreGive(acquisition_mutex);

        if (uart_comm_stream_enabled() &&
            (++telemetry_counter % UART_STREAM_DECIMATION) == 0) {
            uart_sample_t uart_sample = {
                .timestamp_us = event_time_us,
                .raw = {0},
                .speed_rpm = sample.speed_rpm,
                .speed_rad_s = sample.speed_rad_s,
                .speed_rejected = VELOCIDAD_GET_RECHAZADOS(),
            };
            for (size_t i = 0; i < UART_STREAM_CHANNEL_COUNT; i++) {
                uart_sample.raw[i] = channel_raw[telemetry_channels[i]];
            }
            if (!uart_comm_try_send_sample(&uart_sample)) {
                telemetry_dropped++;
            }
        }

        if (telemetry_dropped > 0 &&
            event_time_us - last_telemetry_log_us >= 1000000U) {
            ESP_LOGW(TAG, "Muestras UART descartadas desde último aviso: %lu",
                     (unsigned long)telemetry_dropped);
            telemetry_dropped = 0;
            last_telemetry_log_us = event_time_us;
        }
    }
}

void app_main(void)
{
    ESP_ERROR_CHECK(CONFIGURACION_SPI());

    acquisition_mutex = xSemaphoreCreateMutex();
    if (acquisition_mutex == NULL) {
        ESP_ERROR_CHECK(ESP_ERR_NO_MEM);
    }

    BaseType_t task_result = xTaskCreatePinnedToCore(
        read_task, "read_task", 6144, NULL, 10, &acquisition_task_handle, 0);
    if (task_result != pdPASS) {
        ESP_ERROR_CHECK(ESP_ERR_NO_MEM);
    }

    ESP_ERROR_CHECK(CONFIGURACION_DRDY(acquisition_task_handle));
    esp_err_t mcp_result = mcp_apply_configuration();
    if (mcp_result != ESP_OK) {
        ESP_LOGW(TAG, "MCP3914 no respondió al iniciar (%s); el sensor de velocidad seguirá operando.",
                 esp_err_to_name(mcp_result));
    }
    ESP_ERROR_CHECK(VELOCIDAD_INICIAR());

    esp_err_t uart_result = uart_comm_init(procesar_comando_uart);
    if (uart_result != ESP_OK) {
        ESP_LOGE(TAG, "UART no disponible; adquisición seguirá sin telemetría: %s",
                 esp_err_to_name(uart_result));
    }
    ESP_LOGI(TAG, "Ts ADC=%.1f us. El lazo debe ejecutarse desde el callback por muestra.",
             MCP_TS_US);
    vTaskDelete(NULL);
}


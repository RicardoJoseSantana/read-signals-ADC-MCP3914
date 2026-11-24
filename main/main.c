#include "driver/spi_master.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_task_wdt.h"
#include <math.h>
#include "esp_timer.h"
#include <strings.h>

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
//const uint8_t channels[] = {CHANEL5, CHANEL6, CHANEL7}; // Se leen los canales 5, 6 y 7
//#define NUM_CHANNELS 3
const uint8_t channels[] = {CHANEL3, CHANEL7};
#define NUM_CHANNELS 2
//#define BUFFER_SIZE 20     // Número de muestras a acumular por canal
volatile bool drdy_flag = false;

// Ajustar MCP_MCLK_HZ al cristal/reloj realmente instalado en el MCP3914.
#define MCP_MCLK_HZ 4000000.0 // frecuencia de reloj principal
#define MCP_DMCLK_DIVIDER 4.0 // Divisor de frecuencia del reloj de muestreo (DMCLK) configurado en CONFIG0, esto implica que la frecuencia de muestreo es MCP_MCLK_HZ / (MCP_DMCLK_DIVIDER * MCP_OSR)
#define MCP_OSR 256.0 // Oversampling Ratio (OSR) configurado en CONFIG0
#define MCP_STATUSCOM_VALUE 0x1900FEUL // STATUSCOM: CRC desactivado y formato de datos de 24 bits
#define MCP_CONFIG0_VALUE 0x386050UL // CONFIG0: OSR=256, DMCLK/4, MCLK/4, 2's complement, 24 bits, 1.024V ref, internal clock
#define MCP_CONFIG1_VALUE 0x007700UL // CONFIG1: CH3 y CH7 activos; los demás canales en shutdown
#define CICLOS 60 //2. Número de ciclos de la señal de entrada a medir (por ejemplo, 60 ciclos de 60Hz = 1 seg), aumentar este valor aumenta la resolución de la medición, pero también el tiempo de adquisición y el tamaño del buffer.
#define UART_STREAM_DECIMATION (4U * NUM_CHANNELS)
static volatile uint16_t buffer_size_actual;

static volatile bool Bandera_START = false;

void CONFIGURACION_SPI() //Configuracion del SPI del ADC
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
        .clock_speed_hz = 8 * 1000 * 1000, // 1 MHz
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
    gpio_config(&io_conf1);
    spi_bus_initialize(SPI2_HOST, &buscfg, SPI_DMA_CH_AUTO);
    spi_bus_add_device(SPI2_HOST, &devcfg, &spi);
    ESP_LOGI(TAG, "SPI inicializado");

    gpio_set_level(PIN_RESET, 0); // activar reset
    vTaskDelay(pdMS_TO_TICKS(100));           // esperar mínimo
    gpio_set_level(PIN_RESET, 1); // salir de reset
    vTaskDelay(pdMS_TO_TICKS(100));
}

void mcp_write_reg(uint8_t reg, uint32_t data) // ESCRITURA DE REGISTROS
{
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
    spi_device_transmit(spi, &t);
    }

uint32_t mcp_read_reg(uint8_t reg) // LECTURA DE REGISTROS
{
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
    
    if (spi_device_transmit(spi, &t) == ESP_OK)
    {
        uint32_t value = 0;

        for (int i = 0; i < bytes; i++) {
            value = (value << 8) | rx[i + 1];
        }

        return value;
    }
    return 0;
}

void IRAM_ATTR drdy_isr_handler(void* arg) //Interrupcion DRDY
{
    drdy_flag = true; // solo marcamos que DRDY bajó
}

void CONFIGURACION_DRDY() {  // Configuración de DRDY como interrupción
    gpio_config_t io_conf = {
        .pin_bit_mask = (1ULL << PIN_DRDY),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_NEGEDGE // DRDY activa en flanco descendente
    };
    gpio_config(&io_conf);

    // Instalar ISR service
    gpio_install_isr_service(0);
    gpio_isr_handler_add(PIN_DRDY, drdy_isr_handler, NULL);
}

void mcp_reset(void) //Activa el RESET
{
    gpio_set_level(PIN_RESET, 0); // activar reset
    vTaskDelay(pdMS_TO_TICKS(100));           // esperar mínimo
    gpio_set_level(PIN_RESET, 1); // salir de reset
    vTaskDelay(pdMS_TO_TICKS(10));
}

uint16_t calcular_buffer(double frecuencia)//Modifica el buffer/muestras si cambia la frecuencia
{
    if (!isfinite(frecuencia) || frecuencia <= 0.0) {
        return 0;
    }

    const double tasa_muestreo = MCP_MCLK_HZ / (MCP_DMCLK_DIVIDER * MCP_OSR);
    return (uint16_t)round((tasa_muestreo * CICLOS) / frecuencia);
}

static void procesar_comando_uart(const char *command)
{
    if (strcasecmp(command, "WRITE") == 0)
    {
        ESP_LOGI(TAG, "Escribiendo configuración del MCP3914.");
        mcp_write_reg(STATUSCOM, MCP_STATUSCOM_VALUE);
        mcp_write_reg(CONFIG0, MCP_CONFIG0_VALUE);
        mcp_write_reg(CONFIG1, MCP_CONFIG1_VALUE);
    }
    else if (strcasecmp(command, "READ") == 0)
    {
        ESP_LOGI(TAG, "Leyendo registros del MCP3914.");
        for (size_t i = 0; i < sizeof(reg_addr) / sizeof(reg_addr[0]); i++) {
            uint32_t value = mcp_read_reg(reg_addr[i]);
            ESP_LOGI(TAG, "Registro %s (0x%02X): 0x%06lX",
                     reg_names[i], reg_addr[i], (unsigned long)value);
            vTaskDelay(pdMS_TO_TICKS(50));
        }
    }
    else if (strcasecmp(command, "RESET") == 0)
    {
        ESP_LOGI(TAG, "Restableciendo el MCP3914.");
        mcp_reset();
    }
    else if (strcasecmp(command, "START") == 0)
    {
        ESP_LOGI(TAG, "Iniciando adquisición.");
        Bandera_START = true;
    }
    else if (strcasecmp(command, "STOP") == 0)
    {
        Bandera_START = false;
        ESP_LOGI(TAG, "Adquisición detenida.");
    }
    else if (strcasecmp(command, "FRECUENCIA") == 0 ||
             strcasecmp(command, "FRECUENCIA 60") == 0)
    {
        if (Bandera_START) {
            ESP_LOGW(TAG, "Envía STOP antes de cambiar la frecuencia.");
        } else {
            buffer_size_actual = calcular_buffer(60.0);
            ESP_LOGI(TAG, "Ventana: %u muestras para 60 Hz",
                     (unsigned)buffer_size_actual);
        }
    }
    else {
        ESP_LOGW(TAG, "Comando UART inválido: %s", command);
    }
}

int32_t leer_muestra_ch(uint8_t channel) //Lectura del valor en el ADC
{
    uint8_t tx[4] = {0};
    uint8_t rx[4] = {0};

    // Control Byte: 01 (modo) | dirección del canal | 1 (Read)
    tx[0] = (0x01 << 6) | (channel << 1) | 0x01;

    spi_transaction_t t = {
        .length = 32,          // 1 byte comando + 3 bytes datos
        .tx_buffer = tx,
        .rx_buffer = rx,
    };

    esp_err_t ret = spi_device_transmit(spi, &t);
    if (ret != ESP_OK) return 0;

    int32_t raw_val = ((int32_t)rx[1] << 16) | ((int32_t)rx[2] << 8) | rx[3];

    // Extensión de signo: si bit 23 es 1
    if (raw_val & 0x800000) {
        raw_val |= 0xFF000000;
    }

    return raw_val;
}

void read_task(void *arg) //Lectura de datos del ADC
{
    double sum[NUM_CHANNELS] = {0};
    double sum_sq[NUM_CHANNELS] = {0};
    size_t buffer_index = 0;
    uint32_t stream_sample_count = 0; //buffer para contar muestras transmitidas por UART
    uint32_t telemetry_dropped = 0;
    uint16_t active_window = buffer_size_actual;
    bool was_running = false;

    while (1)
    {
        if (!Bandera_START)
        {
            for (size_t ch = 0; ch < NUM_CHANNELS; ch++) {
                sum[ch] = 0;
                sum_sq[ch] = 0;
            }
            buffer_index = 0;
            was_running = false;
            vTaskDelay(pdMS_TO_TICKS(1));
            continue;
        }

        if (!was_running) {
            active_window = buffer_size_actual;
            if (active_window == 0) {
                ESP_LOGE(TAG, "Tamaño de ventana inválido; no se inicia la adquisición.");
                Bandera_START = false;
                continue;
            }
            was_running = true;
        }

        if (drdy_flag)
        {
            drdy_flag = false;
            bool stream_sample =
                (++stream_sample_count % UART_STREAM_DECIMATION) == 0;
            uint64_t sample_time_us = stream_sample ? esp_timer_get_time() : 0;

            for (size_t ch = 0; ch < NUM_CHANNELS; ch++)
            {
                int32_t raw = leer_muestra_ch(channels[ch]);
                //double voltaje = ((double)raw / 8388608.0) * 800.0;
                double voltaje = ((double)raw / 8388608.0) * 781.8;
                sum[ch] += voltaje;
                sum_sq[ch] += voltaje * voltaje;

                if (stream_sample) {
                    const uart_sample_t sample = {
                        .channel = channels[ch],
                        .timestamp_us = sample_time_us,
                        .raw = raw,
                    };
                    if (!uart_comm_try_send_sample(&sample)) {
                        telemetry_dropped++;
                    }
                }
            }
            buffer_index++;

            if (buffer_index >= active_window)
            {
                for (size_t ch = 0; ch < NUM_CHANNELS; ch++)
                {
                    double offset_real = sum[ch] / active_window;
                    double variance = (sum_sq[ch] / active_window) -
                                      (offset_real * offset_real);
                    if (variance < 0) {
                        variance = 0;
                    }
                    double rms = sqrt(variance);
                    ESP_LOGI(TAG, "CH%u RMS: %.2f mV",
                             (unsigned)channels[ch], rms);
                    sum[ch] = 0;
                    sum_sq[ch] = 0;
                }
                if (telemetry_dropped > 0) {
                    ESP_LOGW(TAG, "Telemetría UART descartada: %lu muestras",
                             (unsigned long)telemetry_dropped);
                    telemetry_dropped = 0;
                }
                buffer_index = 0;
            }
        }
    }
}

void app_main(void)
{   
    buffer_size_actual = calcular_buffer(60.0);
    esp_task_wdt_deinit(); // Desactivar watchdog
    CONFIGURACION_DRDY();
    CONFIGURACION_SPI();
    ESP_ERROR_CHECK(uart_comm_init(procesar_comando_uart));
    xTaskCreatePinnedToCore(read_task, "read_task", 6144, NULL, 10, NULL, 0); //Tarea que lee los valores 
    
    while (1)
    {

    }

}


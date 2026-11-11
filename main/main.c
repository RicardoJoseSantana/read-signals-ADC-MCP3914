#include <stdio.h>
#include "driver/spi_master.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "driver/uart.h"
#include "esp_task_wdt.h"
#include <math.h>
#include "esp_timer.h"

//Para el SPI ADC-MCP3914 //3.3V en AVCC y DVCC, GND en AVGND y DGND
#define PIN_NUM_MOSI 23 //(Master Out Slave In): El ESP32 envía datos al periférico. SDI
#define PIN_RESET 16
#define PIN_NUM_MISO 19 //(Master In Slave Out): El periférico envía datos al ESP32. SDO
#define PIN_NUM_CLK  18 //SCK (Serial Clock): El pulso que marca el ritmo de la transferencia.
#define PIN_NUM_CS   5  //CS (Chip Select): Se usa para "activar" el dispositivo con el que queremos hablar.
#define PIN_DRDY     17 //Data Ready (Datos Listos)

//Comunicacion I2C
#define PIN_SCL     22 //Data Ready (Datos Listos)os)
#define PIN_SDA     21 //Data Ready (Datos Listos)os)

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
    GAIN,STATUSCOM, CONFIG0, CONFIG1,OFFCAL_CH0, GAINCAL_CH0,OFFCAL_CH1, GAINCAL_CH1,OFFCAL_CH2, GAINCAL_CH2,OFFCAL_CH3,
     GAINCAL_CH3, OFFCAL_CH4, GAINCAL_CH4,OFFCAL_CH5, GAINCAL_CH5,OFFCAL_CH6, GAINCAL_CH6,OFFCAL_CH7, GAINCAL_CH7,LOCK_CRC};
const uint8_t channels[] = {CHANEL0, CHANEL1, CHANEL2, CHANEL3}; // Lista de canales a leer 
#define NUM_CHANNELS 4      // Ajustar según tus canales
#define BUFFER_SIZE 20     // Número de muestras a acumular por canal
volatile bool drdy_flag = false;

// Buffers separados por canal
size_t buffer_index = 0;
uint16_t buffer_size_actual=65;
#define CICLOS 2

//Para el UART
#define UART_NUM UART_NUM_0
#define BUF_SIZE (128)
TaskHandle_t task_read = NULL; //Handle de la tarea
static bool Bandera_START = false;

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

void CONFIGURACION_UART() //Configuracion inical UART
{
    uart_config_t uart_configuracion = {
        .baud_rate = 115200,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
        //.rx_flow_ctrl_thresh = 122,
    };

    // Configura el UART
    uart_driver_install(UART_NUM, BUF_SIZE * 2, 0, 0, NULL, 0);
    uart_param_config(UART_NUM, &uart_configuracion);
    uart_set_pin(UART_NUM, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE); // Cambia los números de pin según tu conexión
    ESP_LOGI(TAG, "Comunicacion UART configurado correctamente.");// Info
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
    double muestras_por_ciclo = 3906.0 / frecuencia;
    return (uint16_t)(muestras_por_ciclo * CICLOS);
}

void uart_task(void *arg) //Tarea UART
{
uint8_t data[BUF_SIZE];
uint32_t write_val_ST = 0x1900F0; //STATUSCOM 0x1900FE
uint32_t write_val_C0 = 0x388050; //CONFIG0
uint32_t write_val_C1 = 0x00F000; //CONFIG1 0x00FE00 0x007000 para ON CH7, 6 y 5
//uint32_t write_val_OF0 = 0xFFB1E0; //OFFCAL_CH0
//uint32_t write_val_G0 = 0x800000; //GAINCAL_CH0

    while (1)
    {
        int len = uart_read_bytes(UART_NUM,data,BUF_SIZE - 1,pdMS_TO_TICKS(100));

        if (len > 0)
        {
            data[len] = '\0';   // terminar string
            ESP_LOGI(TAG, "Recibido: %s", data);

            // Eliminar posible '\r' o '\n'
            char *ptr = strchr((char*)data, '\r');
            if (ptr) *ptr = '\0';
            ptr = strchr((char*)data, '\n');
            if (ptr) *ptr = '\0';

            if (strcasecmp((char*)data, "WRITE") == 0)  
            {
                ESP_LOGI(TAG, "Comando WRITE detectado, ESCRIBIENDO registros.");
                mcp_write_reg(STATUSCOM, write_val_ST);
                mcp_write_reg(CONFIG0, write_val_C0);
                mcp_write_reg(CONFIG1, write_val_C1);
                //mcp_write_reg(OFFCAL_CH0, write_val_OF0);
                //mcp_write_reg(GAINCAL_CH0, write_val_G0);

            }
             else if (strcasecmp((char*)data, "READ") == 0)
            {
                ESP_LOGI(TAG, "Comando READ detectado, LEYENDO registros.");
                for (int i = 0; i < 32; i++)
                {
                    uint32_t read_val = mcp_read_reg(reg_addr[i]);
                    ESP_LOGI(TAG, "Registro %s (0x%02X): 0x%06lX", reg_names[i], reg_addr[i],read_val);
                    vTaskDelay(pdMS_TO_TICKS(50));
                }
            }
             else if (strcasecmp((char*)data, "RESET") == 0)
            {
                ESP_LOGI(TAG, "Comando RESET detectado, RESETEANDO a sus valores predeterminados.");
                mcp_reset();
            }
            else if (strcasecmp((char*)data, "START") == 0)
            {
                ESP_LOGI(TAG, "Comando START detectado, INICIANDO LECTURA de datos de voltaje.");
                Bandera_START=true;
            }
            else if (strcasecmp((char*)data, "STOP") == 0)
            {
                ESP_LOGI(TAG, "Comando STOP detectado, DETENIENDO LECTURA de datos de voltaje.");
                Bandera_START=false;
            }
            else if (strcasecmp((char*)data, "FRECUENCIA") == 0)
            {
                ESP_LOGI(TAG, "Comando FRECUENCIA detectado, fijando frecuencia en 60 Hz.");
                double frecuencia=60;
                buffer_size_actual = calcular_buffer(frecuencia);
                ESP_LOGI(TAG, "Buffer actual: %s, Frecuencia: %s ", buffer_size_actual, frecuencia);
            }
             else
            {
                    ESP_LOGW(TAG, "Valor inválido: %s", data);
            }
            // 🔹 Limpiar buffer
            memset(data, 0, BUF_SIZE);
        }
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
    
    int32_t raw_buffer[NUM_CHANNELS][buffer_size_actual];
    double voltaje_buffer[NUM_CHANNELS][buffer_size_actual];
    while (1)
    {
        while (Bandera_START) 
        {
            if (drdy_flag) // Esperamos a que el pin Data Ready (GPIO 4) esté en bajo
            {
                drdy_flag = false; // reset flag
                for (size_t ch = 0; ch < NUM_CHANNELS; ch++)
                {
                    raw_buffer[ch][buffer_index] = leer_muestra_ch(channels[ch]);// Rellena el arreglo Canal / valor raw
                    voltaje_buffer[ch][buffer_index] =((double)raw_buffer[ch][buffer_index] / 8388608.0) * 800.0; // Hace el cambio de raw a voltaje en un nuevo arreglo
                }
                 buffer_index++;
                if (buffer_index >= buffer_size_actual) 
                {
                    for (size_t ch = 0; ch < NUM_CHANNELS; ch++) 
                    {
                        double sum = 0;
                        double sum_sq = 0;

                        for (size_t i = 0; i < buffer_size_actual; i++)
                        {
                            double v = voltaje_buffer[ch][i];
                            sum += v;
                            sum_sq += v * v;
                        }

                        float offset_real= sum / buffer_size_actual; // calcula el offset de los valores tomados
                        float variance = (sum_sq / buffer_size_actual) - (offset_real * offset_real); 
                        if (variance < 0) variance = 0;
                        float rms = sqrtf(variance); //obtiene el valor RMS
                        ESP_LOGI(TAG, "CH%u RMS: %.2f mV", channels[ch], rms);
                    }  

                    buffer_index = 0;
                    vTaskDelay(pdMS_TO_TICKS(1000));
                }  
            }
        }
    }
}

void app_main(void)
{   
    esp_task_wdt_deinit(); // Desactivar watchdog
    CONFIGURACION_DRDY();
    CONFIGURACION_SPI();
    CONFIGURACION_UART(); //Configura y inicializa la comunicacion UART
    xTaskCreatePinnedToCore(uart_task, "uart_task", 2048, NULL, 10, NULL, 1); //Tarea que recibe por puerto serial.
    xTaskCreatePinnedToCore(read_task, "read_task", 6144, NULL, 10, NULL, 0); //Tarea que lee los valores 
    
    while (1)
    {

    }

}


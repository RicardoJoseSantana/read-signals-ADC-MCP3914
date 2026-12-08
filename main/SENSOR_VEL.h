#ifndef SENSOR_VEL_H
#define SENSOR_VEL_H

/*
 * SENSOR_VEL.h
 * Medición de velocidad mecánica con sensor TCRT5000 (canal digital DO)
 * mediante periférico PCNT en ESP32 (GPIO 25), sincronizada con el periodo
 * de muestreo Ts del lazo de adquisición principal (MCP3914 / FOC).
 */

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

// ---------------- Configuración de hardware ----------------
#define SENSOR_GPIO      25    // Pin digital DO del TCRT5000 -> GPIO25
#define SENSOR_PPR       3     // 3 pulsos (marcas) por revolución

typedef struct {
    double t_s;          // Tiempo de la muestra sincronizada (segundos)
    float  rpm;          // Velocidad mecánica en RPM
    float  rad_s;        // Velocidad angular mecánica en rad/s
    bool   vuelta_nueva; // true si en este Ts se completó al menos una vuelta real
} vel_muestra_t;

// Inicializa el periférico PCNT en GPIO 25 (sin crear tareas adicionales).
esp_err_t VELOCIDAD_INICIAR(void);

// Actualiza la estimación de velocidad en el instante timestamp_us (sincronizado con Ts).
// Debe llamarse desde un único contexto escritor (p. ej. read_task) y ejecuta en < 1 us.
void      VELOCIDAD_ACTUALIZAR(uint64_t timestamp_us, vel_muestra_t *muestra);

// Consultas rápidas (thread-safe) del último estado calculado.
float     VELOCIDAD_GET_RPM(void);
float     VELOCIDAD_GET_RAD_S(void);
uint32_t  VELOCIDAD_GET_RECHAZADOS(void);
uint64_t  VELOCIDAD_GET_LAST_UPDATE_US(void);

#endif // SENSOR_VEL_H

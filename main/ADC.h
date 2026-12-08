#ifndef MCP3914_ADC_H
#define MCP3914_ADC_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    uint64_t sequence;
    uint64_t timestamp_us;
    int32_t current_raw[3]; // ia=CH7, ib=CH6, ic=CH5
    int32_t voltage_raw[3]; // va=CH3, vb=CH2, vc=CH1
    float speed_rpm;        // Velocidad mecánica sincronizada con Ts (RPM)
    float speed_rad_s;      // Velocidad angular mecánica sincronizada con Ts (rad/s)
    bool speed_new_rev;     // true cuando en esta muestra Ts se completó una vuelta real
} mcp3914_sample_t;

typedef void (*mcp3914_sample_callback_t)(const mcp3914_sample_t *sample);

bool mcp3914_get_latest_sample(mcp3914_sample_t *sample);
// The callback runs in the acquisition task and must finish within Ts.
void mcp3914_set_sample_callback(mcp3914_sample_callback_t callback);
// Nominal MCP3914 input differential in mV (internal VREF=1.2 V, PGA gain=1).
float mcp3914_raw_to_millivolts(int32_t raw);

#endif

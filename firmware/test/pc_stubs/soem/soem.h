/* PC test of the axis layer: the part of SOEM's context ecat_axes_bind() reads (never called). */
#pragma once
#include <stdint.h>
typedef struct {
    uint8_t *outputs;
    uint8_t *inputs;
} ec_slavet;
typedef struct ecx_context {
    ec_slavet *slavelist;
} ecx_contextt;

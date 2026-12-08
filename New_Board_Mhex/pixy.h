#ifndef PIXY_H
#define PIXY_H

#include <stdint.h>
#include <stdbool.h>
#include "xmc_uart.h"

#define PIXY_UART                 (XMC_UART0_CH0)
#define PIXY_RESPONSE_TIMEOUT_MS  (300U)
#define PIXY_MAX_PAYLOAD          (255U)
#define PIXY_MAX_BLOCKS           (18U)
#define CLOSE_WIDTH               100

typedef struct
{
    uint16_t hardware_version;
    uint8_t  firmware_major;
    uint8_t  firmware_minor;
    uint16_t firmware_build;
    char     firmware_type[11];
} Pixy2Version;

typedef struct
{
    uint16_t signature;
    uint16_t x;
    uint16_t y;
    uint16_t width;
    uint16_t height;
    int16_t  angle;
    uint8_t  tracking_index;
    uint8_t  age;
} Pixy2Block;

uint32_t Sys_Millis(void);
bool Pixy2_UartReadByteUntil(uint8_t *value, uint32_t deadline_ms);
bool Pixy2_GetVersion(Pixy2Version *version);
bool Pixy2_GetBlocks(uint8_t signature_mask, uint8_t max_blocks,
                     Pixy2Block *blocks, uint8_t *block_count);
uint8_t beacon_sensing(void);

#endif
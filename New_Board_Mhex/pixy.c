#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include "xmc_gpio.h"
#include "xmc_uart.h"
#include "cybsp.h"
#include "pixy.h"
#include "cy_utils.h"
#include <stdio.h>

#define STAND   0
#define FORWARD 1
#define LEFT    2
#define REVERSE 3
#define RIGHT   4

// #define CLOSE_WIDTH 100 //CHANGE THIS NUMBER LATER IF NEEDED. FOR BEACON SENSING
// if the width of the beacon is greater than this number, then we are close enough to the beacon to turn around and go back to the other beacon.

// int _write(int file, char *ptr, int len)
// {
//    (void)file;
//    for (int i = 0; i < len; i++){
//        if (ptr[i] == '\n'){
//            XMC_UART_CH_Transmit(CYBSP_DEBUG_UART_HW, '\r');
//        }
//        XMC_UART_CH_Transmit(CYBSP_DEBUG_UART_HW, ptr[i]);
//    }
//    return len;
// }

static volatile uint32_t g_milliseconds = 0U;

void SysTick_Handler(void)
{
    ++g_milliseconds;
}
 uint32_t Sys_Millis(void)
{
    return g_milliseconds;
}

static void Pixy2_UartWriteByte(uint8_t value)
{
    XMC_UART_CH_Transmit(PIXY_UART, (uint16_t)value);
}

static void Pixy2_UartWrite(const uint8_t *data, uint16_t length)
{
    uint16_t i;
    for (i = 0U; i < length; ++i)
    {
        Pixy2_UartWriteByte(data[i]);
    }
}

bool Pixy2_UartReadByteUntil(uint8_t *value, uint32_t deadline_ms)
{
    const uint32_t rx_flags =
        (uint32_t)(XMC_UART_CH_STATUS_FLAG_RECEIVE_INDICATION |
                   XMC_UART_CH_STATUS_FLAG_ALTERNATIVE_RECEIVE_INDICATION);

    while ((int32_t)(Sys_Millis() - deadline_ms) < 0)
    {
        uint32_t status = XMC_UART_CH_GetStatusFlag(PIXY_UART);

        if ((status & XMC_UART_CH_STATUS_FLAG_DATA_LOST_INDICATION) != 0U)
        {
            XMC_UART_CH_ClearStatusFlag(
                PIXY_UART, XMC_UART_CH_STATUS_FLAG_DATA_LOST_INDICATION);
            return false;
        }

        if ((status & rx_flags) != 0U)
        {
            *value = (uint8_t)XMC_UART_CH_GetReceivedData(PIXY_UART);
            XMC_UART_CH_ClearStatusFlag(PIXY_UART, rx_flags);

            return true;
        }
    }

    return false;
}

static uint16_t Pixy2_ReadU16LE(const uint8_t *data)
{
    return (uint16_t)((uint16_t)data[0] | ((uint16_t)data[1] << 8));
}

static void Pixy2_SendRequest(uint8_t packet_type,
                              const uint8_t *payload,
                              uint8_t payload_length)
{
    Pixy2_UartWriteByte(0xAEU);
    Pixy2_UartWriteByte(0xC1U);
    Pixy2_UartWriteByte(packet_type);
    Pixy2_UartWriteByte(payload_length);

    if ((payload != NULL) && (payload_length > 0U))
    {
        Pixy2_UartWrite(payload, payload_length);
    }
}

static bool Pixy2_ReadResponse(uint8_t *response_type,
                               uint8_t *payload,
                               uint8_t *payload_length,
                               uint32_t timeout_ms)
{
    uint32_t deadline = Sys_Millis() + timeout_ms;

    uint8_t previous = 0U;
    uint8_t current = 0U;
    uint8_t length = 0U;
    uint8_t checksum_low = 0U;
    uint8_t checksum_high = 0U;

    uint16_t calculated_checksum = 0U;
    uint16_t received_checksum;
    uint16_t i;

    for (;;)
    {
        if (!Pixy2_UartReadByteUntil(&current, deadline))
        {
            return false;
        }

        if ((previous == 0xAFU) && (current == 0xC1U))
        {
            break;
        }

        previous = current;
    }

    if (!Pixy2_UartReadByteUntil(response_type, deadline))
    {
        return false;
    }

    if (!Pixy2_UartReadByteUntil(&length, deadline))
    {
        return false;
    }

    if (!Pixy2_UartReadByteUntil(&checksum_low, deadline))
    {
        return false;
    }

    if (!Pixy2_UartReadByteUntil(&checksum_high, deadline))
    {
        return false;
    }

    received_checksum =
        (uint16_t)checksum_low |
        ((uint16_t)checksum_high << 8);

    for (i = 0U; i < length; ++i)
    {
        if (!Pixy2_UartReadByteUntil(&payload[i], deadline))
        {
            return false;
        }

        calculated_checksum =
            (uint16_t)(calculated_checksum + payload[i]);
    }

    if (calculated_checksum != received_checksum)
    {
        return false;
    }

    *payload_length = length;

    return true;
}

static bool Pixy2_Exchange(uint8_t request_type,
                           const uint8_t *request_payload,
                           uint8_t request_length,
                           uint8_t *response_type,
                           uint8_t *response_payload,
                           uint8_t *response_length)
{
    Pixy2_SendRequest(request_type, request_payload, request_length);

    return Pixy2_ReadResponse(response_type,
                              response_payload,
                              response_length,
                              PIXY_RESPONSE_TIMEOUT_MS);
}

bool Pixy2_GetVersion(Pixy2Version *version)
{
    uint8_t response_type = 0U;
    uint8_t response_length = 0U;
    uint8_t response_payload[PIXY_MAX_PAYLOAD];

    if (version == NULL)
    {
        return false;
    }

    /* getVersion request = packet type 14 (0x0E), no payload. */
    if (!Pixy2_Exchange(0x0EU, NULL, 0U,
                        &response_type, response_payload, &response_length))
    {
        return false;
    }

    if ((response_type != 0x0FU) || (response_length != 16U))
    {
        return false;
    }

    version->hardware_version = Pixy2_ReadU16LE(&response_payload[0]);
    version->firmware_major   = response_payload[2];
    version->firmware_minor   = response_payload[3];
    version->firmware_build   = Pixy2_ReadU16LE(&response_payload[4]);
    memcpy(version->firmware_type, &response_payload[6], 10U);
    version->firmware_type[10] = '\0';

    return true;
}

bool Pixy2_GetBlocks(uint8_t signature_mask,
                     uint8_t max_blocks,
                     Pixy2Block *blocks,
                     uint8_t *block_count)
{
    uint8_t request_payload[2];
    uint8_t response_type = 0U;
    uint8_t response_length = 0U;
    uint8_t response_payload[PIXY_MAX_PAYLOAD];
    uint16_t i;
    uint8_t count;

    if ((block_count == NULL) || (max_blocks > PIXY_MAX_BLOCKS) ||
        ((max_blocks > 0U) && (blocks == NULL)))
    {
        return false;
    }

    request_payload[0] = signature_mask;
    request_payload[1] = max_blocks;

    if (!Pixy2_Exchange(0x20U, request_payload, 2U,
                        &response_type, response_payload, &response_length))
    {
        return false;
    }

    if ((response_type != 0x21U) || ((response_length % 14U) != 0U))
    {
        return false;
    }

    count = (uint8_t)(response_length / 14U);
    if (count > max_blocks)
    {
        return false;
    }

    for (i = 0U; i < count; ++i)
    {
        const uint8_t *record = &response_payload[(uint16_t)(i * 14U)];

        blocks[i].signature      = Pixy2_ReadU16LE(&record[0]);
        blocks[i].x              = Pixy2_ReadU16LE(&record[2]);
        blocks[i].y              = Pixy2_ReadU16LE(&record[4]);
        blocks[i].width          = Pixy2_ReadU16LE(&record[6]);
        blocks[i].height         = Pixy2_ReadU16LE(&record[8]);
        blocks[i].angle          = (int16_t)Pixy2_ReadU16LE(&record[10]);
        blocks[i].tracking_index = record[12];
        blocks[i].age            = record[13];
    }

    *block_count = count;
    return true;
}

volatile uint8_t  g_pixy_version_ok = 0U;
volatile uint8_t  g_pixy_comm_ok = 0U;
volatile uint8_t  g_pixy_detected = 0U;
volatile uint8_t  g_pixy_block_count = 0U;
volatile uint16_t g_pixy_signature = 0U;
volatile uint16_t g_pixy_x = 0U;
volatile uint16_t g_pixy_y = 0U;
volatile uint16_t g_pixy_width = 0U;
volatile uint16_t g_pixy_height = 0U;
volatile int16_t  g_pixy_angle = 0;

//Make states for the state machine
typedef enum {   
    STATE_APPROACH, 
    STATE_TURN_AROUND, 
    STATE_SEARCH     
 } nav_state_t;

static nav_state_t state = STATE_APPROACH; //Make the state variable and start it in the aaproach state
// static bool lost_old_beacons = false;

//State machine for beacon sensing and movement between the 2 beacons
uint8_t beacon_sensing(void){

    //Declare some vars
    // printf("Here");

    int x_max = 315;

    int x_center = x_max / 2;

    //Declare these to pass into Pixy2_GetBlocks
    Pixy2Block blocks[PIXY_MAX_BLOCKS];
    uint8_t block_count = 0;

        //configures an array of bloks and puts the biggest one at blocks[0]. If it doesnt return true, return (not a good read.)
        if (!Pixy2_GetBlocks(0xFFU, 10U, blocks, &block_count)){
            // printf("pixy read failed\r\n");
            return -1;
        }//if - error

        switch (state){
            case (STATE_APPROACH):
                if(block_count == 0){
                    state = STATE_SEARCH;
                    return LEFT;
                }//if
                else if (blocks[0].width > CLOSE_WIDTH) {        // tune this number
                    state = STATE_TURN_AROUND;
                    return LEFT;
                }//else if
                //IF OFF COURSE, STEER.
                else if (blocks[0].x > x_center  + 20){ //Beacons are right of center
                    // printf("turn right\n");
                    return RIGHT;
                }//if
                else if (blocks[0].x < x_center - 20){ //Beacons are left of center
                    // printf("turn left\n");
                    return LEFT;
                }//else if
                else {
                    // printf("walk forward\n");                    // centered: stay on course
                    return FORWARD;
                }//else
                break;

            case STATE_TURN_AROUND:
            //If no beacons in sight, search for them
                if (block_count == 0) {
                    state = STATE_SEARCH;            // old beacons gone, now look for the new ones
                    return LEFT;
                }//if
                //Else turn around until the old beacons leave view
                else {
                    // printf("turning around (turn left until the old beacons leave view)\n");
                    return LEFT;
                }//else
                break;


                //Lost, so rotate until you see something.
            case STATE_SEARCH:
                if (block_count > 0) {
                    state = STATE_APPROACH;      // found something, steering takes over
                    return FORWARD;
                }
                else {
                    // printf("turn left (searching)\n");
                    return LEFT;
                }
                break;


        }//switch
}//beacon_sensing
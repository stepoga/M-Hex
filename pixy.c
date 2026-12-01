#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include "xmc_gpio.h"
#include "xmc_uart.h"
#include "cybsp.h"
#include "cy_utils.h"
#include <stdio.h>

#define PIXY_UART                    (XMC_UART2_CH0)
#define PIXY_RESPONSE_TIMEOUT_MS    (300U)
#define PIXY_MAX_PAYLOAD             (255U)
#define PIXY_MAX_BLOCKS              (18U)

#define DXL_UART                     (XMC_UART1_CH0)
#define DXL_BAUDRATE                  (57600U)


#define CLOSE_WIDTH 100 //CHANGE THIS NUMBER LATER IF NEEDED. FOR BEACON SENSING
// if the width of the beacon is greater than this number, then we are close enough to the beacon to turn around and go back to the other beacon.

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

int _write(int file, char *ptr, int len)
{
   (void)file;
   for (int i = 0; i < len; i++){
       if (ptr[i] == '\n'){
           XMC_UART_CH_Transmit(CYBSP_DEBUG_UART_HW, '\r');
       }
       XMC_UART_CH_Transmit(CYBSP_DEBUG_UART_HW, ptr[i]);
   }
   return len;
}

static volatile uint32_t g_milliseconds = 0U;

void SysTick_Handler(void)
{
    ++g_milliseconds;
}
 uint32_t Pixy2_Millis(void)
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

static bool Pixy2_UartReadByteUntil(uint8_t *value, uint32_t deadline_ms)
{
    const uint32_t rx_flags =
        (uint32_t)(XMC_UART_CH_STATUS_FLAG_RECEIVE_INDICATION |
                   XMC_UART_CH_STATUS_FLAG_ALTERNATIVE_RECEIVE_INDICATION);

    while ((int32_t)(Pixy2_Millis() - deadline_ms) < 0)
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
    uint32_t deadline = Pixy2_Millis() + timeout_ms;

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

void dynamixel_broadcast_packet(uint8_t *packet, uint16_t length){
    for (uint16_t i = 0; i < length; i++)
    {
        XMC_UART_CH_Transmit(DXL_UART, packet[i]);
    }

    //Wait until the final stop bit has left the TX pin
    while ((XMC_UART_CH_GetStatusFlag(DXL_UART) & XMC_UART_CH_STATUS_FLAG_TRANSMISSION_IDLE) == 0U)
    {
        //Wait
    }
}

void dynamixel_send_packet(uint8_t *packet, uint16_t length)
{
    uint16_t i = 0;

    for (uint16_t i = 0; i < length-1; i++)
    {
        XMC_UART_CH_Transmit(DXL_UART, packet[i]);
    }

    __disable_irq();

    XMC_UART_CH_Transmit(DXL_UART, packet[i]);

    //Wait until the final stop bit has left the TX pin
    while ((XMC_UART_CH_GetStatusFlag(DXL_UART) &
            XMC_UART_CH_STATUS_FLAG_TRANSMISSION_IDLE) == 0U)
    {
        //Wait
    }

    __enable_irq();
}

void dynamixel_rx(void){

    XMC_GPIO_CONFIG_t rx_pin_config =
    {
        .mode = XMC_GPIO_MODE_INPUT_TRISTATE
    };


}

// void dynamixel_tx(void)
// {
//     XMC_GPIO_CONFIG_t tx_pin_config =
//     {
//         .mode            = XMC_GPIO_MODE_OUTPUT_PUSH_PULL_ALT1,
//         .output_level    = XMC_GPIO_OUTPUT_LEVEL_HIGH,
//         .output_strength = XMC_GPIO_OUTPUT_STRENGTH_STRONG_SOFT_EDGE 
//     };

//     /* Configure USIC UART, then select its RX input before starting it. */
//     XMC_UART_CH_Init(PIXY_UART, &uart_config);

//     XMC_UART_CH_SetInputSource(PIXY_UART,
//                                XMC_UART_CH_INPUT_RXD,
//                                USIC2_C0_DX0_P5_1);

//     XMC_UART_CH_Start(PIXY_UART);

//     /* Configure the physical pins after starting the USIC channel. */
//     XMC_GPIO_Init(XMC_GPIO_PORT5, 0U, &tx_pin_config);
//     XMC_GPIO_Init(XMC_GPIO_PORT5, 1U, &rx_pin_config);

// }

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

uint8_t led_on_packet[] =
{
    0xFF, 0xFF, 0xFD, 0x00, // Header
    0xFE,                   // Broadcast ID
    0x09, 0x00,             // Packet length
    0x83,                   // Sync Write instruction
    0x41, 0x00,             // LED address (65)
    0x01, 0x00,             // Data length (1 byte)
    0x01,                   // Servo ID
    0x01,                   // LED ON
    0x1E, 0x27              // CRC
};

// int main(void)
// {
//     cy_rslt_t result;

//     /* Initialize the device and board peripherals */
//     result = cybsp_init();
//     if (result != CY_RSLT_SUCCESS)
//     {
//         CY_ASSERT(0);
//     }

//     Pixy2Version version;
//     Pixy2Block blocks[PIXY_MAX_BLOCKS];
//     uint8_t block_count = 0U;

//     SystemCoreClockUpdate();

//     /* 1 ms system tick for UART receive timeouts. */
//     if (SysTick_Config(SystemCoreClock / 1000U) != 0U)
//     {
//         while (1)
//         {
//             /* SysTick configuration error */
//         }
//     }

//     XMC_UART_CH_ClearStatusFlag(
//         PIXY_UART,
//         (uint32_t)  (XMC_UART_CH_STATUS_FLAG_RECEIVE_INDICATION |
//                     XMC_UART_CH_STATUS_FLAG_ALTERNATIVE_RECEIVE_INDICATION |
//                     XMC_UART_CH_STATUS_FLAG_DATA_LOST_INDICATION)
//     );

//     // /* First, verify the UART link using Pixy2's version request. */
//     g_pixy_version_ok = (uint8_t)Pixy2_GetVersion(&version);

//     if (g_pixy_version_ok)
//     {
//         printf("\r\nPixy2 UART Communication: SUCCESS\r\n");

//         printf("Hardware Version: %u\r\n",
//             (unsigned int)version.hardware_version);

//         printf("Firmware Version: %u.%u\r\n",
//             (unsigned int)version.firmware_major,
//             (unsigned int)version.firmware_minor);

//         printf("Firmware Build: %u\r\n",
//             (unsigned int)version.firmware_build);

//         printf("Firmware Type: %s\r\n",
//             version.firmware_type);
//     }
//     else
//     {
//         printf("\r\nERROR: Pixy2 communication failed!\r\n");
//     }

//     dynamixel_broadcast_packet(led_on_packet, sizeof(led_on_packet));

//     while (1)
//     {
//         if (Pixy2_GetBlocks(0xFFU, 10U, blocks, &block_count)) //asking for the collction of data the pixy is currently seeing
//         {
//             g_pixy_comm_ok = 1U;
//             g_pixy_block_count = block_count; //how many beacons it's seeing

//             if (block_count > 0U)
//             {
//                 g_pixy_detected = 1U;

//                 g_pixy_signature = blocks[0].signature; //A signature is 'red beacon'
//                 //Have to determine what x & y would be the middle (from docs)
//                 //Determine 
//                 g_pixy_x = blocks[0].x;
//                 g_pixy_y = blocks[0].y;
//                 g_pixy_width = blocks[0].width;
//                 g_pixy_height = blocks[0].height;
//                 g_pixy_angle = blocks[0].angle;

//                 printf("Block 0: sig=%u x=%u y=%u w=%u h=%u angle=%d\r\n",
//                     (unsigned int)g_pixy_signature,
//                     (unsigned int)g_pixy_x,
//                     (unsigned int)g_pixy_y,
//                     (unsigned int)g_pixy_width,
//                     (unsigned int)g_pixy_height,
//                     (int)g_pixy_angle);
//             }
//             else
//             {
//                 g_pixy_detected = 0U;
//             }
//         }
//         else
//         {
//             g_pixy_comm_ok = 0U;
//             g_pixy_detected = 0U;
//         }
//     }
// } //main



//Make states for the state machine
typedef enum {   
    STATE_APPROACH, 
    STATE_TURN_AROUND, 
    STATE_SEARCH     
 } nav_state_t;

static nav_state_t state = STATE_APPROACH; //Make the state variable and start it in the aaproach state
// static bool lost_old_beacons = false;

//State machine for beacon sensing and movement between the 2 beacons
void beacon_sensing(){

    //Declare some vars

    int x_max = 315;

    int x_center = x_max / 2;

    //Declare these to pass into Pixy2_GetBlocks
    Pixy2Block blocks[PIXY_MAX_BLOCKS];
    uint8_t block_count = 0;

        //configures an array of bloks and puts the biggest one at blocks[0]. If it doesnt return true, return (not a good read.)
        if (!Pixy2_GetBlocks(0xFFU, 10U, blocks, &block_count)){
            printf("pixy read failed\r\n");
            return;
        }//if - error

        switch (state){
            case (STATE_APPROACH):
                if(block_count == 0){
                    state = STATE_SEARCH;
                }//if
                else if (blocks[0].width > CLOSE_WIDTH) {        // tune this number
                    state = STATE_TURN_AROUND;
                }//else if
                //IF OFF COURSE, STEER.
                else if (blocks[0].x > x_center  + 20){ //Beacons are right of center
                    printf("turn right\n");
                }//if
                else if (blocks[0].x < x_center - 20){ //Beacons are left of center
                    printf("turn left\n");
                }//else if
                else {
                    printf("walk forward\n");                    // centered: stay on course
                }//else
                break;

            case STATE_TURN_AROUND:
            //If no beacons in sight, search for them
                if (block_count == 0) {
                    state = STATE_SEARCH;            // old beacons gone, now look for the new ones
                }//if
                //Else turn around until the old beacons leave view
                else {
                    printf("turning around (turn left until the old beacons leave view)\n");
                }//else
                break;


                //Lost, so rotate until you see something.
            case STATE_SEARCH:
                if (block_count > 0) {
                    state = STATE_APPROACH;      // found something, steering takes over
                }
                else {
                    printf("turn left (searching)\n");
                }
                break;


        }//switch
}//beacon_sensing
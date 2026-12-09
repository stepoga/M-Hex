#include <stdint.h>
#include "buehler.h"
#include "xmc_gpio.h"
#include "xmc_uart.h"
#include "dynamixel.h"
#include <stdio.h>
#include <stdbool.h>
#include "pixy.h"

#define DXL_RX_TIMEOUT      5U

#define FORWARD_MASK        0x10
#define LEFT_MASK           0x80
#define REVERSE_MASK        0x40
#define RIGHT_MASK          0x20
#define STAND_MASK          0x08
#define MODE_SELECT_MASK    0x01

#define STAND   0
#define FORWARD 1
#define LEFT    2
#define REVERSE 3
#define RIGHT   4

//Configure XMC uart pin for receiving dynamixel communication
void dynamixel_rx(void)
{
    XMC_GPIO_SetMode(
        XMC_GPIO_PORT2, 
        10U, 
        XMC_GPIO_MODE_INPUT_TRISTATE
    );
   
    XMC_UART_CH_SetInputSource(
        DXL_UART, 
        XMC_UART_CH_INPUT_RXD, 
        4U
    );

    XMC_USIC_CH_RXFIFO_Flush(DXL_UART);
    
    XMC_UART_CH_ClearStatusFlag(DXL_UART,
        XMC_UART_CH_STATUS_FLAG_RECEIVE_INDICATION |
        XMC_UART_CH_STATUS_FLAG_ALTERNATIVE_RECEIVE_INDICATION |
        XMC_UART_CH_STATUS_FLAG_DATA_LOST_INDICATION);
}

//Configure XMC uart pin for transmitting packets to dynamixel
void dynamixel_tx(void)
{
    XMC_UART_CH_SetInputSource(
        DXL_UART,
        XMC_UART_CH_INPUT_RXD,
        7U
    );

    XMC_GPIO_SetMode(
        XMC_GPIO_PORT2, 
        10U, 
        XMC_GPIO_MODE_OUTPUT_PUSH_PULL_ALT7
    );

}

/**
 * @brief Sends a Dynamixel Protocol 2.0 packet over UART
 * 
 * @param packet Pointer to the buffer where the packet is stored
 * @param length The length of the packet to send
 * 
 * @note Momentarily disables interrupts to ensure that switching to RX mode is not delayed.
 */
void dynamixel_send_packet(uint8_t *packet, uint16_t length)
{
    dynamixel_tx();

    uint16_t i = 0;

    for (i = 0; i < length-1; i++)
    {
        XMC_UART_CH_Transmit(DXL_UART, packet[i]);
    }

    __disable_irq();

    XMC_UART_CH_Transmit(DXL_UART, packet[i]);

    //Wait for the final byte to be transmitted before switching back to RX mode
    while (XMC_USIC_CH_GetTransmitBufferStatus(DXL_UART) == XMC_USIC_CH_TBUF_STATUS_BUSY)
    {
    }

    XMC_UART_CH_ClearStatusFlag(DXL_UART, XMC_UART_CH_STATUS_FLAG_TRANSMITTER_FRAME_FINISHED);
    while ((XMC_UART_CH_GetStatusFlag(DXL_UART) &
            XMC_UART_CH_STATUS_FLAG_TRANSMITTER_FRAME_FINISHED) == 0U)
    {
    }

    dynamixel_rx();
    __enable_irq();
}

//Receives a single byte from the Dynamixel bus, with a timeout
static bool dynamixel_receive_byte(uint8_t *byte, uint32_t timeout_ms)
{
    uint32_t start = Sys_Millis();

    while ((uint32_t)(Sys_Millis() - start) < timeout_ms)
    {
        if (!XMC_USIC_CH_RXFIFO_IsEmpty(DXL_UART))
        {
            *byte = (uint8_t)XMC_USIC_CH_RXFIFO_GetData(DXL_UART);
            return true;
        }
    }
    return false;
}

/**
 * @brief Receives a Dynamixel Protocol 2.0 status packet over UART
 * 
 * @param packet Pointer to the buffer where the packet is stored
 * @param max_length The maximum length of the packet to receive
 * @return total number of bytes received, or 0 on timeout / buffer overflow
 */
uint16_t dynamixel_receive_packet(uint8_t *packet, uint16_t max_length)
{

    const uint8_t header[4] = {0xFFU, 0xFFU, 0xFDU, 0x00U};
    uint8_t match = 0U;

    if (max_length < 11U) //Minimum valid status packet is 11 bytes
    {
        return 0U;
    }

    //Sync to the 4-byte header (0xFF 0xFF 0xFD 0x00)
    while (match < 4U)
    {
        uint8_t b = 0U;
        if (!dynamixel_receive_byte(&b, DXL_RX_TIMEOUT))
        {
            return 0U;
        }

        if (b == header[match])
        {
            //Byte is in expected position
            packet[match++] = b;
        }
        else if (b == 0xFFU)
        {
            //Byte is 0xFF, but not in expected position. Could be start of header
            match = (match == 2U) ? 2U : 1U;
            packet[0] = 0xFFU;
            if (match == 2U)
            {
                packet[1] = 0xFFU;
            }
        }
        else
        {
            //No header match
            match = 0U;
        }
    }

    //Read ID (byte 4), LEN_L (byte 5), LEN_H (byte 6)
    for (uint16_t i = 4U; i < 7U; i++)
    {
        if (!dynamixel_receive_byte(&packet[i], DXL_RX_TIMEOUT))
        {
            return 0U;
        }
    }

    //Calculate full packet length and verify buffer capacity
    uint16_t payload_len = (uint16_t)packet[5] | ((uint16_t)packet[6] << 8U);
    uint16_t total_len   = 7U + payload_len;

    if (total_len > max_length)
    {
        return 0U;
    }

    //Read remaining bytes (Instruction, Error, Parameters, 2-byte CRC)
    for (uint16_t i = 7U; i < total_len; i++)
    {
        if (!dynamixel_receive_byte(&packet[i], DXL_RX_TIMEOUT))
        {
            return 0U;
        }
    }

    return total_len;
}

//Dynamixel provided CRC-16 calculation function
unsigned short update_crc(unsigned short crc_accum, unsigned char *data_blk_ptr, unsigned short data_blk_size)
{
    unsigned short i, j;
    static const unsigned short crc_table[256] = {
        0x0000, 0x8005, 0x800F, 0x000A, 0x801B, 0x001E, 0x0014, 0x8011,
        0x8033, 0x0036, 0x003C, 0x8039, 0x0028, 0x802D, 0x8027, 0x0022,
        0x8063, 0x0066, 0x006C, 0x8069, 0x0078, 0x807D, 0x8077, 0x0072,
        0x0050, 0x8055, 0x805F, 0x005A, 0x804B, 0x004E, 0x0044, 0x8041,
        0x80C3, 0x00C6, 0x00CC, 0x80C9, 0x00D8, 0x80DD, 0x80D7, 0x00D2,
        0x00F0, 0x80F5, 0x80FF, 0x00FA, 0x80EB, 0x00EE, 0x00E4, 0x80E1,
        0x00A0, 0x80A5, 0x80AF, 0x00AA, 0x80BB, 0x00BE, 0x00B4, 0x80B1,
        0x8093, 0x0096, 0x009C, 0x8099, 0x0088, 0x808D, 0x8087, 0x0082,
        0x8183, 0x0186, 0x018C, 0x8189, 0x0198, 0x819D, 0x8197, 0x0192,
        0x01B0, 0x81B5, 0x81BF, 0x01BA, 0x81AB, 0x01AE, 0x01A4, 0x81A1,
        0x01E0, 0x81E5, 0x81EF, 0x01EA, 0x81FB, 0x01FE, 0x01F4, 0x81F1,
        0x81D3, 0x01D6, 0x01DC, 0x81D9, 0x01C8, 0x81CD, 0x81C7, 0x01C2,
        0x0140, 0x8145, 0x814F, 0x014A, 0x815B, 0x015E, 0x0154, 0x8151,
        0x8173, 0x0176, 0x017C, 0x8179, 0x0168, 0x816D, 0x8167, 0x0162,
        0x8123, 0x0126, 0x012C, 0x8129, 0x0138, 0x813D, 0x8137, 0x0132,
        0x0110, 0x8115, 0x811F, 0x011A, 0x810B, 0x010E, 0x0104, 0x8101,
        0x8303, 0x0306, 0x030C, 0x8309, 0x0318, 0x831D, 0x8317, 0x0312,
        0x0330, 0x8335, 0x833F, 0x033A, 0x832B, 0x032E, 0x0324, 0x8321,
        0x0360, 0x8365, 0x836F, 0x036A, 0x837B, 0x037E, 0x0374, 0x8371,
        0x8353, 0x0356, 0x035C, 0x8359, 0x0348, 0x834D, 0x8347, 0x0342,
        0x03C0, 0x83C5, 0x83CF, 0x03CA, 0x83DB, 0x03DE, 0x03D4, 0x83D1,
        0x83F3, 0x03F6, 0x03FC, 0x83F9, 0x03E8, 0x83ED, 0x83E7, 0x03E2,
        0x83A3, 0x03A6, 0x03AC, 0x83A9, 0x03B8, 0x83BD, 0x83B7, 0x03B2,
        0x0390, 0x8395, 0x839F, 0x039A, 0x838B, 0x038E, 0x0384, 0x8381,
        0x0280, 0x8285, 0x828F, 0x028A, 0x829B, 0x029E, 0x0294, 0x8291,
        0x82B3, 0x02B6, 0x02BC, 0x82B9, 0x02A8, 0x82AD, 0x82A7, 0x02A2,
        0x82E3, 0x02E6, 0x02EC, 0x82E9, 0x02F8, 0x82FD, 0x82F7, 0x02F2,
        0x02D0, 0x82D5, 0x82DF, 0x02DA, 0x82CB, 0x02CE, 0x02C4, 0x82C1,
        0x8243, 0x0246, 0x024C, 0x8249, 0x0258, 0x825D, 0x8257, 0x0252,
        0x0270, 0x8275, 0x827F, 0x027A, 0x826B, 0x026E, 0x0264, 0x8261,
        0x0220, 0x8225, 0x822F, 0x022A, 0x823B, 0x023E, 0x0234, 0x8231,
        0x8213, 0x0216, 0x021C, 0x8219, 0x0208, 0x820D, 0x8207, 0x0202
    };

    for(j = 0; j < data_blk_size; j++)
    {
        i = ((unsigned short)(crc_accum >> 8) ^ data_blk_ptr[j]) & 0xFF;
        crc_accum = (crc_accum << 8) ^ crc_table[i];
    }

    return crc_accum;
}

//Configure EEPROM of a dynamixel servo to desired settings
//NEVER PUT THIS IN A SUPERLOOP. WILL DESTROY YOUR SERVO IF YOU DO. ONLY RUN ONCE.
void setup_dynamixel(void){
    uint8_t rx_buf[64];

    //Turn torque off
    uint8_t tx_packet[13] = {0xFF, 0xFF, 0xFD, 0x00, 
                            0x01, //Servo ID
                            0x06, 
                            0x00, 
                            0x03, 
                            0x40, 
                            0x00, 
                            0x00, 
                            0x00, 0x00 }; //Turn torque off for servo ID

    uint16_t crc = update_crc(0, tx_packet, 11);
    tx_packet[11] = crc & 0xFF;        
    tx_packet[12] = (crc >> 8) & 0xFF; 

    dynamixel_send_packet(tx_packet, sizeof(tx_packet));
    uint16_t rx_len = dynamixel_receive_packet(rx_buf, sizeof(rx_buf));

    if (rx_len > 0U)
    {
        printf("Received %u bytes:", rx_len);
        for (uint16_t i = 0U; i < rx_len; i++)
        {
            printf(" %02X", rx_buf[i]);
        }
        printf("\n");
    }
    else
    {
        printf("No response (timeout)\n");
    }

    //Changes operating mode to velocity control
    tx_packet[8] = 0x0B; 
    tx_packet[10] = 0x01;
    crc = update_crc(0, tx_packet, 11);
    tx_packet[11] = crc & 0xFF;
    tx_packet[12] = (crc >> 8) & 0xFF;

    dynamixel_send_packet(tx_packet, sizeof(tx_packet));
    rx_len = dynamixel_receive_packet(rx_buf, sizeof(rx_buf));

    if (rx_len > 0U)
    {
        printf("Received %u bytes:", rx_len);
        for (uint16_t i = 0U; i < rx_len; i++)
        {
            printf(" %02X", rx_buf[i]);
        }
        printf("\n");
    }
    else
    {
        printf("No response (timeout)\n");
    }

    //Change return delay time to 40
    tx_packet[8] = 0x09; 
    tx_packet[10] = 0x14;
    crc = update_crc(0, tx_packet, 11);
    tx_packet[11] = crc & 0xFF;
    tx_packet[12] = (crc >> 8) & 0xFF;

    dynamixel_send_packet(tx_packet, sizeof(tx_packet));
    rx_len = dynamixel_receive_packet(rx_buf, sizeof(rx_buf));

    if (rx_len > 0U)
    {
        printf("Received %u bytes:", rx_len);
        for (uint16_t i = 0U; i < rx_len; i++)
        {
            printf(" %02X", rx_buf[i]);
        }
        printf("\n");
    }
    else
    {
        printf("No response (timeout)\n");
    }

    //Change servo ID
    tx_packet[8] = 0x07; 
    tx_packet[10] = 0x04; //New ID
    crc = update_crc(0, tx_packet, 11);
    tx_packet[11] = crc & 0xFF;
    tx_packet[12] = (crc >> 8) & 0xFF;

    dynamixel_send_packet(tx_packet, sizeof(tx_packet));
    rx_len = dynamixel_receive_packet(rx_buf, sizeof(rx_buf));

    if (rx_len > 0U)
    {
        printf("Received %u bytes:", rx_len);
        for (uint16_t i = 0U; i < rx_len; i++)
        {
            printf(" %02X", rx_buf[i]);
        }
        printf("\n");
    }
    else
    {
        printf("No response (timeout)\n");
    }

    //Turn torque on
    tx_packet[4] = 0x01; //New ID
    tx_packet[8] = 0x40;
    tx_packet[10] = 0x01;
    crc = update_crc(0, tx_packet, 11);
    tx_packet[11] = crc & 0xFF;
    tx_packet[12] = (crc >> 8) & 0xFF;

    dynamixel_send_packet(tx_packet, sizeof(tx_packet));
    rx_len = dynamixel_receive_packet(rx_buf, sizeof(rx_buf));

    if (rx_len > 0U)
    {
        printf("Received %u bytes:", rx_len);
        for (uint16_t i = 0U; i < rx_len; i++)
        {
            printf(" %02X", rx_buf[i]);
        }
        printf("\n");
    }
    else
    {
        printf("No response (timeout)\n");
    }

}

static void dxl_wait_bus_idle(void)
{
    uint8_t junk;
    uint32_t start = Sys_Millis();
    while (dynamixel_receive_byte(&junk, 3U)) {
        if (Sys_Millis() - start > 50U) break;
    }
}

static int16_t le16(const uint8_t *p)
{
    return (int16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

uint8_t sync_read_current(void){

    uint8_t tx_packet[20] = {
        0xFF, 0xFF, 0xFD, 0x00,             //Header
        0xFE,                               //Broadcast
        0x0D,0x00,                          //Length
        0x82,                               //Sync Read
        0x7E, 0x00,                         //Present current
        0x02, 0x00,                         //Read 2 bytes
        0x01,0x02,0x03,0x04,0x05,0x06,      //Servo IDs
        0x00, 0x00                          //CRC
    }; //Sync read currrent for all motors

    uint16_t crc = update_crc(0, tx_packet, 18);
    tx_packet[18] = crc & 0xFF;
    tx_packet[19] = (crc >> 8) & 0xFF;

    uint8_t rx_buf[32], fresh = 0;
    dynamixel_send_packet(tx_packet, sizeof(tx_packet));

    for (uint8_t m = 0; m < LEGS_ACTIVE; m++) {
        uint16_t rx_len = dynamixel_receive_packet(rx_buf, sizeof(rx_buf));
        if(rx_len < 11) break;
        if (rx_len != 13) continue;

        uint16_t calc_crc = update_crc(0, rx_buf, rx_len - 2U);
        uint16_t rx_crc   = (uint16_t)rx_buf[rx_len - 2U] | ((uint16_t)rx_buf[rx_len - 1U] << 8U);
        uint8_t  id       = rx_buf[4];
        if (calc_crc != rx_crc || id < 1U || id > LEGS_ACTIVE) continue;

        present_current[id] = (float)le16(&rx_buf[9]);
        fresh |= (uint8_t)(1U << (id - 1));
    }

    if (fresh != 0x3F) dxl_wait_bus_idle();
    return fresh;
}

static int32_t le32(const uint8_t *p)
{
    return (int32_t)((uint32_t)p[0] | ((uint32_t)p[1] << 8) |
                     ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24));
}

//Read the present position and velocity of all 6 dynamixel servos
uint8_t sync_read_state(void)
{
    uint8_t tx[20] = {
        0xFF,0xFF,0xFD,0x00,    //Header
        0xFE,                   //Broadcast
        0x0D, 0x00,             //Length 13
        0x82,                   //Sync read
        0x80,0x00,              //Present velocity address
        0x08,0x00,              //Read 8 bytes (velocity + position)
        1,2,3,4,5,6,            //All servo IDS
        0,0                     //CRC
    };

    uint16_t crc = update_crc(0, tx, 18);
    tx[18] = crc & 0xFF;
    tx[19] = crc >> 8;

    uint8_t rx[32], fresh = 0;
    dynamixel_send_packet(tx, sizeof(tx));

    for (int m = 0; m < LEGS_ACTIVE; m++) {
        uint16_t n = dynamixel_receive_packet(rx, sizeof(rx));
        if (n < 11) break;
        uint16_t rx_crc = (uint16_t)(rx[n-2] | (rx[n-1] << 8));
        uint8_t id = rx[4];
        if (id < 1 || id > LEGS_ACTIVE) continue;   
        if (n != 19) continue;
        present_velocity[id] = (float)le32(&rx[9])  * 0.06 * 0.229 / 10.0f;
        present_position[id] = (float)le32(&rx[13]) * 0.088;
        fresh |= (uint8_t)(1U << (id - 1));
    }
    if (fresh != 0x3F) dxl_wait_bus_idle();
    return fresh;
}

//Sends a sync write packet to all 6 dynamixel servos to set their goal velocity
void sync_write_velocity(void) {
    // 14 fixed bytes + 5 bytes per motor (1 ID + 4 data bytes) = 44 bytes for 6 motors
    uint8_t tx_packet[14 + 5 * LEGS_ACTIVE];
    uint16_t pkt_len = (4 + 5 * LEGS_ACTIVE) + 3;

    tx_packet[0]  = 0xFF;
    tx_packet[1]  = 0xFF;
    tx_packet[2]  = 0xFD;
    tx_packet[3]  = 0x00;
    tx_packet[4]  = 0xFE;                     //Broadcast ID
    tx_packet[5]  = pkt_len & 0xFF;           //Length_L (0x25 for 6 motors)
    tx_packet[6]  = (pkt_len >> 8) & 0xFF;    //Length_H (0x00)
    tx_packet[7]  = 0x83;                     //Sync write
    tx_packet[8]  = 0x68;                     //Start Address_L: 104 (Goal Velocity)
    tx_packet[9]  = 0x00;                     //Start Address_H
    tx_packet[10] = 0x04;                     //Data Length_L: 4 bytes
    tx_packet[11] = 0x00;                     //Data Length_H

    uint16_t idx = 12;
    for (uint8_t id = 1; id <= LEGS_ACTIVE; id++) {
       
        //Convert float velocity to nearest signed 32-bit tick
        float scaled = goal_velocity[id] / .06 / 0.229 *10.0f;
        int32_t raw_vel = (int32_t)(scaled + (scaled >= 0.0f ? 0.5f : -0.5f));

        //TODO
        // Clamp to Velocity Limit so the motor doesn't silently reject the command

        uint32_t uval = (uint32_t)raw_vel; //Safe unsigned cast for right-shifting negative values

        tx_packet[idx++] = id;
        tx_packet[idx++] = (uint8_t)(uval & 0xFF);
        tx_packet[idx++] = (uint8_t)((uval >> 8) & 0xFF);
        tx_packet[idx++] = (uint8_t)((uval >> 16) & 0xFF);
        tx_packet[idx++] = (uint8_t)((uval >> 24) & 0xFF);
    }

    uint16_t crc = update_crc(0, tx_packet, idx);
    tx_packet[idx++] = crc & 0xFF;
    tx_packet[idx++] = (crc >> 8) & 0xFF;

    dynamixel_send_packet(tx_packet, idx);
}

void initialize_gait()
{
    uint32_t now = Sys_Millis();
    uint32_t period_ms = 2000;
    float duty = 0.55f;
    float sweep_deg = 55.0;
    float down_deg = -30.0f;
    float phases[LEGS_ACTIVE + 1] = {
        0.0f, 
        0.0f, 0.5f, 0.0f,
        0.5f, 0.0f, 0.5f
    };
    int8_t directions[LEGS_ACTIVE + 1] = {
        0, 
        1, 1, 1,
        -1, -1, -1
    };
    bool pronk = false;

    for (int i = 1; i <= LEGS_ACTIVE; i++)
    {

        buehler_init(
            &buehler_clocks[i],
            now,
            period_ms,              //Period (ms)
            duty,                   //Duty factor
            sweep_deg,              //Sweep (degrees)
            down_deg,               //Down angle
            phases[i],              //Phase
            directions[i],          //Direction
            pronk                   //Pronk
        );
    }
}

void update_gait()
{
    uint32_t now = Sys_Millis();
    uint32_t period_ms = 2000;
    float duty = 0.55f;
    float sweep_deg = 55.0;
    float down_deg = -30.0f;
    float phases[LEGS_ACTIVE + 1] = {
        0.0f, 
        0.0f, 0.5f, 0.0f,
        0.5f, 0.0f, 0.5f
    };

    int8_t directions[LEGS_ACTIVE + 1] = {
        0, 
        1, 1, 1,
        -1, -1, -1
    };
    bool pronk = false;

    switch(cur_gait){
        case STAND:
            directions[1] = 1;
            directions[2] = 1;
            directions[3] = 1;
            directions[4] = -1;
            directions[5] = -1;
            directions[6] = -1;
            break;

        case FORWARD:
            period_ms = 2500;
            duty = 0.60f;
            sweep_deg = 45.0;
            down_deg = -20.0f;
            directions[1] = 1;
            directions[2] = 1;
            directions[3] = 1;
            directions[4] = -1;
            directions[5] = -1;
            directions[6] = -1;
            break;

        case LEFT:
            period_ms = 4500;
            duty = 0.70f;
            sweep_deg = 20.0;
            down_deg = -15.0f;
            directions[1] = -1;
            directions[2] = -1;
            directions[3] = -1;
            directions[4] = -1;
            directions[5] = -1;
            directions[6] = -1;
            break;

        case REVERSE:
            period_ms = 4000;
            duty = 0.75f;
            sweep_deg = 25.0;
            down_deg = -10.0f;
            directions[1] = -1;
            directions[2] = -1;
            directions[3] = -1;
            directions[4] = 1;
            directions[5] = 1;
            directions[6] = 1;
            break;

        case RIGHT:
            period_ms = 4500;
            duty = 0.70f;
            sweep_deg = 20.0;
            down_deg = -15.0f;
            directions[1] = 1;
            directions[2] = 1;
            directions[3] = 1;
            directions[4] = 1;
            directions[5] = 1;
            directions[6] = 1;
            break;

        default:
            //Don't do anything. Not sure how we got here
            break;
    }

    if(cur_gait == STAND){
        for(int leg = 1; leg <= LEGS_ACTIVE; leg++){
            buehler_set_direction(&buehler_clocks[leg], directions[leg]);
        }
    }else{
        for (int i = 1; i <= LEGS_ACTIVE; i++)
        {

            buehler_init(
                &buehler_clocks[i],
                now,
                period_ms,              //Period (ms)
                duty,                   //Duty factor
                sweep_deg,              //Sweep (degrees)
                down_deg,               //Down angle
                phases[i],              //Phase
                directions[i],          //Direction
                pronk                   //Pronk
            );
        }
    }

}


uint8_t beacon_sensing2(void);
void init_state(void);
/**
 * @brief Reads a single byte from the ESP32 UART and interprets it as a command for the robot
 * 
 * @return Integer value that corresponds to the user command, or -1 if no command was received
 */
int8_t get_user_command(void)
{
    /* Check for incoming user commands */
    if (!XMC_USIC_CH_RXFIFO_IsEmpty(ESP_UART)) {

        uint8_t byte =
            (uint8_t)XMC_USIC_CH_RXFIFO_GetData(ESP_UART);

        /* Toggle autonomous mode */
        if (byte != 0 && ((byte & MODE_SELECT_MASK) == 0U)) {
            autonomous = !autonomous;

            if (autonomous)
                init_state();

            return STAND;
        }

        /* Process manual commands */
        if (!autonomous && byte != 0) {

            if ((byte & FORWARD_MASK) == 0U)
                return FORWARD;

            if ((byte & LEFT_MASK) == 0U)
                return LEFT;

            if ((byte & REVERSE_MASK) == 0U)
                return REVERSE;

            if ((byte & RIGHT_MASK) == 0U)
                return RIGHT;

            if ((byte & STAND_MASK) == 0U)
                return STAND;
        }
    }

    /* Poll Pixy2 independently of ESP commands */
    if (autonomous)
        return beacon_sensing2();

    /* No new command in manual mode */
    return -1;
}

volatile bool first_time = true;
float baseline_current;
float baseline_offset;
float delta_offset = 0.01;
volatile bool tried_lowering = true;


void adapt_gait(float accumulated_current){
    if(first_time){
        baseline_current = accumulated_current;
        baseline_offset = buehler_get_down(&buehler_clocks[1]);
        first_time = !first_time;
    }else{
        printf("%f\n", baseline_current);
        printf("%f\n", accumulated_current);
        printf("%f\n", baseline_offset);


        if(accumulated_current > baseline_current){
            // buehler_set baseline_offset
            for(int i = 1; i <= LEGS_ACTIVE; i++){
                buehler_set_down(&buehler_clocks[i],baseline_offset);
            }


            if(tried_lowering){
                tried_lowering = !tried_lowering;
            }
           
        }else{
            baseline_current = accumulated_current;


            if(tried_lowering){
                baseline_offset -= (baseline_offset*delta_offset);
            }else{
                baseline_offset += (baseline_offset*delta_offset);
            }


            for(int i = 1; i <= LEGS_ACTIVE; i++){
                buehler_set_down(&buehler_clocks[i],baseline_offset);
            }
        }
    }
}

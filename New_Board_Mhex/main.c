

/******************************************************************************
* File Name:   main.c
*
* Description: This is the source code for the XMC MCU: Empty Application
*              Template for ModusToolbox.
*
* Related Document: See README.md
*
******************************************************************************

*                                                                              
*****************************************************************************/

#include "cybsp.h"
#include "cy_utils.h"
#include <stdio.h>
#include <stdint.h>
#include "i2c.h"
#include "accelerometer.h"
#include "pixy.h"


//Forwarded functions
int16_t get_acceleration(void);
uint32_t Pixy2_Millis(void);
void beacon_sensing(void);
bool Pixy2_UartReadByteUntil(uint8_t *value, uint32_t deadline_ms);


volatile bool flipped = false; //'flipped' flagI don't understand that 

void IRQ3_Handler(void){ //Naming specific to XMC1400 (from CTRL+P -> startup_XMC14 file)
    flipped = true; //Set the robot to flipped
} // ERU0_0_IRQHandler (interrupt handler function)


// MAIN FOR ACCELERATION/FLIPPED: 
// int main(void)
// {
//     cy_rslt_t result;

//     /* Initialize the device and board peripherals */
//     result = cybsp_init();
//     if (result != CY_RSLT_SUCCESS)
//     {
//         CY_ASSERT(0);
//     }


// write_accel_reg(0x32, 0x30);  // IG_THS1: sensitivity
// write_accel_reg(0x33, 0x00);  // IG_DUR1: no hold time
// write_accel_reg(0x30, 0x50);  // IG_CFG1: 6D mode, Z-down event
// write_accel_reg(0x22, 0x20);  // CTRL3: send interrupt 1 out the INT1 pin


// uint8_t reg = 0x31;      // IG_SRC1
// uint8_t src;
// i2c_write_bytes(XMC_I2C1_CH0, ACCEL_ADDR, &reg, 1);
// i2c_read_bytes(XMC_I2C1_CH0, ACCEL_ADDR | 1, &src, 1);
// printf("IG_SRC1 = 0x%02X\n\r", src);


//     int auto_mode = 0;
//     while (1) {

//         int16_t z = get_acceleration();
//         if (z < -8000) {        // about -0.5 g
//             printf("Flipped!\n");
//         }
//         XMC_Delay(100);


//         if(auto_mode == 1){
//             //Write state machine code here for beacons
            

//         }
//     }//while(1)


// }


// //Test main for accelerometer:
// int main(void)
// {
//     cy_rslt_t result = cybsp_init();
//     if (result != CY_RSLT_SUCCESS) { CY_ASSERT(0); }

//     configure_ctrl1();            // accelerometer on, 100 Hz
//     write_accel_reg(0x32, 0x30);  // IG_THS1
//     write_accel_reg(0x33, 0x00);  // IG_DUR1
//     write_accel_reg(0x30, 0x60);  // IG_CFG1: Z-high event
//     write_accel_reg(0x22, 0x20);  // CTRL3: send it out INT1

//     NVIC_ClearPendingIRQ((IRQn_Type)3); //# musst math OGU
//     NVIC_EnableIRQ((IRQn_Type)3);

//     while (1) {
//         if (flipped) {
//         printf("Flipped!\n\r");
//         XMC_Delay(500);      // wait for the bouncing to settle
//         flipped = false;     // throw away any repeats that came in meanwhile
//         }
//     }
// }

//pixy main
int main(void)
{
    cy_rslt_t result = cybsp_init();
    if (result != CY_RSLT_SUCCESS) { CY_ASSERT(0); }

    SystemCoreClockUpdate();
    if (SysTick_Config(SystemCoreClock / 1000U) != 0U) { while (1) {} }

    printf("boot\r\n");

    XMC_UART_CH_ClearStatusFlag(PIXY_UART,
        (uint32_t)(XMC_UART_CH_STATUS_FLAG_RECEIVE_INDICATION |
                   XMC_UART_CH_STATUS_FLAG_ALTERNATIVE_RECEIVE_INDICATION |
                   XMC_UART_CH_STATUS_FLAG_DATA_LOST_INDICATION));

    /* Step 1: confirm the link before testing the state machine. */
    Pixy2Version version;
    while (!Pixy2_GetVersion(&version))
    {
        printf("pixy version failed, retrying\r\n");
        uint32_t t = Pixy2_Millis() + 500U;
        while ((int32_t)(Pixy2_Millis() - t) < 0) { }
    }
    printf("pixy fw %u.%u build %u\r\n",
           (unsigned)version.firmware_major,
           (unsigned)version.firmware_minor,
           (unsigned)version.firmware_build);

    /* Step 2: run the state machine at ~20 Hz. */
    uint32_t next_tick = Pixy2_Millis();
    while (1)
    {
        if ((int32_t)(Pixy2_Millis() - next_tick) >= 0)
        {
            next_tick = Pixy2_Millis() + 50U;
            beacon_sensing();
        }
    }
}

/* [] END OF FILE */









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


#define PIXY_UART                    (XMC_UART1_CH1)


//Forwarded functions
int16_t get_acceleration(void);
uint32_t Pixy2_Millis(void);
void beacon_sensing(void);
bool Pixy2_UartReadByteUntil(uint8_t *value, uint32_t deadline_ms);

//MAIN FOR ACCELERATION/FLIPPED: 
// int main(void)
// {
//     cy_rslt_t result;

//     /* Initialize the device and board peripherals */
//     result = cybsp_init();
//     if (result != CY_RSLT_SUCCESS)
//     {
//         CY_ASSERT(0);
//     }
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

//MAIN FOR PIXY:
int main(void)
{
    cy_rslt_t result = cybsp_init();
    printf("boot\r\n");
    if (result != CY_RSLT_SUCCESS) { CY_ASSERT(0); }

    SystemCoreClockUpdate();
    if (SysTick_Config(SystemCoreClock / 1000U) != 0U) { while (1) {} }

    XMC_UART_CH_ClearStatusFlag(PIXY_UART,
        (uint32_t)(XMC_UART_CH_STATUS_FLAG_RECEIVE_INDICATION |
                   XMC_UART_CH_STATUS_FLAG_ALTERNATIVE_RECEIVE_INDICATION |
                   XMC_UART_CH_STATUS_FLAG_DATA_LOST_INDICATION));

    // (keep your Pixy2_GetVersion check here if you like)



    
    uint32_t next_tick = 0U;
    while (1)
    {
        // if ((int32_t)(Pixy2_Millis() - next_tick) >= 0)
        // {
        //     next_tick = Pixy2_Millis() + 50U;   // run about 20 times per second
        //     beacon_sensing();
        // }

        uint8_t rx = 0xAA;
        Pixy2_UartReadByteUntil(&rx, 1000U);
        printf("rx: %x\r\n", rx);

    }





}

/* [] END OF FILE */







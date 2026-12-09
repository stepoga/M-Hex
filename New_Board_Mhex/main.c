#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include "cybsp.h"
#include "cy_utils.h"
#include <stdio.h>
#include <math.h>
#include "pd_control.h"
#include "buehler.h"
#include "dynamixel.h"
#include "i2c.h"
#include "accelerometer.h"
#include "pixy.h"

// #define CYBSP_DEBUG_UART_HW            (XMC_UART1_CH1)

//Buehler clocks for each leg
Buehler buehler_clocks[LEGS_ACTIVE + 1];

//Gait adaptation code
float accumulated_current;

//Motor values
float present_velocity[LEGS_ACTIVE + 1];
float present_position[LEGS_ACTIVE + 1];
float present_current[LEGS_ACTIVE + 1];
float goal_velocity[LEGS_ACTIVE + 1];

//Rewritable globals
float desired_vel;
float desired_theta; 
volatile float standing_theta = 0.0f;
float actual_vel;
float actual_theta;
float kp;
float kd;
float control_signal;

//Hard coded vales for each direction
const uint8_t STAND = 0;
const uint8_t FORWARD = 1;
const uint8_t LEFT = 2;
const uint8_t REVERSE = 3;
const uint8_t RIGHT = 4;

volatile bool autonomous = false;

//Want the robot to start in a standing position
int8_t cur_gait = -1;
int8_t command = STAND;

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

//Forwarded functions
int16_t get_acceleration(void);
uint32_t Sys_Millis(void);
uint8_t beacon_sensing(void);
bool Pixy2_UartReadByteUntil(uint8_t *value, uint32_t deadline_ms);


void IRQ3_Handler(void){ //Naming specific to XMC1400 (from CTRL+P -> startup_XMC14 file)
    standing_theta += 180.0f;
    standing_theta = fmod(standing_theta,360.0f);
    command = STAND; //Set the robot to flipped

}


volatile bool perform_gait_adaptation = false;

void IRQ21_Handler(void)
{
    XMC_CCU4_SLICE_ClearEvent(CCU40_CC40, XMC_CCU4_SLICE_IRQ_ID_PERIOD_MATCH);
    perform_gait_adaptation = !perform_gait_adaptation;
    // printf("%f\n", accumulated_current);
}



int main(void)
{
    cy_rslt_t result;

    /* Initialize the device and board peripherals */
    result = cybsp_init();
    if (result != CY_RSLT_SUCCESS)
    {
        CY_ASSERT(0);
    }

    SystemCoreClockUpdate();

    /* 1 ms system tick */
    if (SysTick_Config(SystemCoreClock / 1000U) != 0U)
    {
        while (1)
        {
            /* SysTick configuration error */
        }
    }

    XMC_Delay(3000U); //Wait for ESP32 to boot up
    // printf("testing");

    //Configure accelerometer
    configure_ctrl1();            // accelerometer on, 100 Hz
    write_accel_reg(0x32, 0x30);  // IG_THS1
    write_accel_reg(0x33, 0x00);  // IG_DUR1
    write_accel_reg(0x30, 0xE0);  // IG_CFG1: Z-high event, or Z-low event (can happen on both edges)
    write_accel_reg(0x22, 0x20);  // CTRL3: send it out INT1

    NVIC_ClearPendingIRQ((IRQn_Type)3); //# musst math OGU
    NVIC_EnableIRQ((IRQn_Type)3);

    NVIC_ClearPendingIRQ((IRQn_Type)21); //# musst math OGU
    NVIC_EnableIRQ((IRQn_Type)21);
    XMC_CCU4_SLICE_StartTimer(CCU40_CC40);

    XMC_USIC_CH_RXFIFO_Flush(ESP_UART);

    uint8_t torque_on_packet[26] =
    {
        0xFF, 0xFF, 0xFD, 0x00, //Header
        0xFE,                   //Broadcast ID
        0x13, 0x00,             //Packet length
        0x83,                   //Sync Write instruction
        0x40, 0x00,             //Torque address (64)
        0x01, 0x00,             //Data length (1 byte)
        0x01,                   //Servo ID
        0x01,                   //Torque ON
        0x02,
        0x01,
        0x03,
        0x01,
        0x04,
        0x01,
        0x05,
        0x01,
        0x06,
        0x01,
        0x00, 0x00              //CRC
    };

    int count = 0;
    uint8_t fresh = 0; //0x3F means all servos responded

    uint16_t crc = update_crc(0, torque_on_packet, 24);
    torque_on_packet[24] = crc & 0xFF;
    torque_on_packet[25] = (crc >> 8) & 0xFF;

    for(int k = 0; k <= 6; k++){
        goal_velocity[k] = 0.0;
    }

    sync_write_velocity();

    dynamixel_send_packet(torque_on_packet, sizeof(torque_on_packet));
    initialize_gait(cur_gait);

    while(1)
    {

        //Superloop
        if(count % 10 == 0){
            // fresh = sync_read_current();

            // if(fresh == 0x3F){
            //     for(int i =1; i <= LEGS_ACTIVE; i++){
            //         accumulated_current += fabs(present_current[i]);
            //     }
            // }
        }

        fresh = sync_read_state();


        uint32_t now = Sys_Millis();

        for(int i = 1; i <= LEGS_ACTIVE; i++){
            
            //Calculate new velocity using PD controller
            BuehlerDesired desired;

            if(command != -1 && command != cur_gait){
                cur_gait = command;
                update_gait();

                if(command == STAND){
                    kp = 0.0008;
                    kd = 1.0;

                }else{
                    kp = 0.005;
                    kd = 1.0;
                }

            }

            if(cur_gait == STAND){
                desired_theta = standing_theta;
                desired_vel = 0.0f;
            }else if(buehler_update(&buehler_clocks[i], now, &desired)){
                desired_theta = desired.position_deg;
                desired_vel = desired.velocity_deg_per_ms;
            }

            actual_theta = present_position[i];
            actual_vel = present_velocity[i];

            control_signal = pd_controller(actual_theta, desired_theta, actual_vel, desired_vel, kp, kd);

            goal_velocity[i] = actual_vel + control_signal;

        }

        sync_write_velocity();
        count++;

        command = get_user_command();

    }

}
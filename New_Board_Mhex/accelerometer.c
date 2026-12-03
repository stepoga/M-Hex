#include "cybsp.h"
#include "cy_utils.h"
#include "i2c.h"
#include <stdio.h>
#include "accelerometer.h"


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


#define CTRL1_REG    0x20          // CTRL1 register address
#define CTRL1_VALUE  0x67          // AODR=0110 (100 Hz), BDU=0, Z/Y/X enabled


//Only using 1 accelerometer
//Returns true if the I2C write succeeded (sensor ACK'd) and false if not. Doesn't take addresses since the address, register and value are all fixed by the defines.
bool configure_ctrl1() //Configure the first accelerometer
{
    uint8_t data[2] = { CTRL1_REG, CTRL1_VALUE };
    return i2c_write_bytes(XMC_I2C1_CH1, ACCEL_ADDR, data, 2);
}//configure_ctrl1



//combine_bytes (Not exactly sure what this does - fix later)
int16_t combine_bytes(uint8_t high_byte, uint8_t low_byte) {
    return (int16_t)((high_byte << 8) | low_byte);
}//combine_bytes

//Function to get acceleration and return it
int16_t get_acceleration(void){

    configure_ctrl1();

    //FIRST SENSOR:
    uint8_t data = 0b10101000; // 0x28 + SUB[7] increment bit
    uint8_t read_data[6];
    i2c_write_bytes(XMC_I2C1_CH1, 0x3C, &data, 1);
    i2c_read_bytes(XMC_I2C1_CH1, 0x3D, read_data, 6);

    int16_t x = combine_bytes(read_data[1], read_data[0]);
    int16_t y = combine_bytes(read_data[3], read_data[2]);
    int16_t z = combine_bytes(read_data[5], read_data[4]);

    printf("SENSOR 1: X = %d  G's = %f\n\rY = %d  G's = %f\n\rZ = %d  G's = %f\n\r\n\r\n\r",
        x, x / 16384.0, 
        y, y / 16384.0, 
        z, z / 16384.0
    );

    XMC_Delay(500);

    return combine_bytes(read_data[5], read_data[4]);
}//get_acceleration


//====================================================================
//INTERRUPT STUFF:
//====================================================================

//Idea: When the robot flips over, fire an interrupt to set a flipped flag to true. Then main() will see it and print "flipped" to the terminal since it's slow to do that in an interrupt handler function.


//Write bit field function from lab 4 --> this writes to a part of a register.
//Changes registers inside the XMC, which the processor reaches through a memory address
void wr_bit_field(uint32_t reg_addr, int bit_pos, int field_size, int value) {
    volatile uint32_t *reg = (volatile uint32_t *)(uintptr_t)reg_addr;

    uint32_t data = *reg;

    uint32_t mask = (1 << (field_size + 1)) - 1; // CHECK

    mask = mask << bit_pos;

    // Clear field
    data &= ~mask;

    // Set field
    data |= (value << bit_pos);

    *reg = data;
}//wr_bit_field

// Write one byte to one register inside the accelerometer
bool write_accel_reg(uint8_t reg, uint8_t value)
{
    uint8_t data[2] = { reg, value };
    return i2c_write_bytes(XMC_I2C1_CH1, ACCEL_ADDR, data, 2);
}



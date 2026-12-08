#include "cybsp.h"
#include "cy_retarget_io.h"
#include "xmc_gpio.h"
#include "xmc_uart.h"

#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>

#define PORT XMC_GPIO_PORT0

#define DAT 4
#define CMD 5
#define ATT 6
#define CLK 11

#define UART          XMC_USIC0_CH1
#define UART_BAUD     115200U
#define POLL_INTERVAL 20U

#define HIGH(pin) XMC_GPIO_SetOutputHigh(PORT, pin)
#define LOW(pin)  XMC_GPIO_SetOutputLow(PORT, pin)
#define READ(pin) XMC_GPIO_GetInput(PORT, pin)

#define UP    0x10
#define RIGHT 0x20
#define DOWN  0x40
#define LEFT  0x80

#define BUTTONS_RELEASED 0xFF

static volatile uint32_t ticks = 0;

void SysTick_Handler(void)
{
    ticks++;
}

static void delay_init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;

    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

static void delay_us(uint32_t us)
{
    uint32_t start = DWT->CYCCNT;
    uint32_t cycles = (SystemCoreClock / 1000000U) * us;

    while ((uint32_t)(DWT->CYCCNT - start) < cycles)
        __NOP();
}

static void uart_init(void)
{
    XMC_UART_CH_Start(UART);
}

static void uart_send_buttons(uint8_t buttons)
{
    XMC_UART_CH_Transmit(UART, buttons);
}

static void ps2_init(void)
{
    HIGH(CMD);
    HIGH(CLK);
    HIGH(ATT);

    XMC_GPIO_SetMode(
        PORT, CMD,
        XMC_GPIO_MODE_OUTPUT_PUSH_PULL
    );

    XMC_GPIO_SetMode(
        PORT, CLK,
        XMC_GPIO_MODE_OUTPUT_PUSH_PULL
    );

    XMC_GPIO_SetMode(
        PORT, ATT,
        XMC_GPIO_MODE_OUTPUT_PUSH_PULL
    );

    XMC_GPIO_SetMode(
        PORT, DAT,
        XMC_GPIO_MODE_INPUT_PULL_UP
    );
}

static uint8_t ps2_transfer(uint8_t tx)
{
    uint8_t rx = 0;

    for (int i = 0; i < 8; i++) {
        LOW(CLK);

        if (tx & (1U << i))
            HIGH(CMD);
        else
            LOW(CMD);

        delay_us(5);

        HIGH(CLK);

        delay_us(2);

        if (READ(DAT))
            rx |= (1U << i);

        delay_us(3);
    }

    HIGH(CMD);

    delay_us(20);

    return rx;
}

static bool ps2_poll(uint8_t rx[9])
{
    LOW(ATT);
    delay_us(20);

    rx[0] = ps2_transfer(0x01);
    rx[1] = ps2_transfer(0x42);
    rx[2] = ps2_transfer(0x00);

    if (rx[2] != 0x5A) {
        HIGH(ATT);
        return false;
    }

    int length;

    switch (rx[1]) {
        case 0x41:
            length = 5;
            break;

        case 0x73:
            length = 9;
            break;

        case 0x79:
            length = 9;
            break;

        default:
            HIGH(ATT);
            return false;
    }

    for (int i = 3; i < length; i++)
        rx[i] = ps2_transfer(0x00);

    if (rx[1] == 0x79) {
        for (int i = 9; i < 21; i++)
            ps2_transfer(0x00);
    }

    delay_us(20);
    HIGH(ATT);

    return true;
}

int main(void)
{
    cy_rslt_t result = cybsp_init();

    if (result != CY_RSLT_SUCCESS)
        XMC_ASSERT("bruh", 0);

    cy_retarget_io_init(CYBSP_DEBUG_UART_HW);

    SystemCoreClockUpdate();

    delay_init();
    ps2_init();
    uart_init();

    SysTick_Config(SystemCoreClock / 1000U);

    delay_us(500000);

    printf("PS2 UART bridge started\r\n");
    printf("SPI: Bit-banged GPIO\r\n");
    printf("UART: 115200 baud\r\n");

    uint32_t last_poll = ticks;

    uint8_t previous_buttons = BUTTONS_RELEASED;
    bool was_connected = false;

    while (1) {
        if ((uint32_t)(ticks - last_poll) < POLL_INTERVAL)
            continue;

        last_poll = ticks;

        uint8_t rx[9] = {0};
        uint8_t buttons = BUTTONS_RELEASED;

        if (ps2_poll(rx)) {
            buttons = rx[3];

            if (!was_connected) {
                printf("Controller connected\r\n");
                printf("Controller mode: 0x%02X\r\n", rx[1]);

                was_connected = true;
            }
        } else {
            if (was_connected) {
                printf("Controller disconnected\r\n");
                was_connected = false;
            }
        }

        uart_send_buttons(buttons);

        if (buttons != previous_buttons) {
            printf("Buttons: 0x%02X\r\n", buttons);

            if (!(buttons & UP))
                printf("UP\r\n");

            if (!(buttons & RIGHT))
                printf("RIGHT\r\n");

            if (!(buttons & DOWN))
                printf("DOWN\r\n");

            if (!(buttons & LEFT))
                printf("LEFT\r\n");

            previous_buttons = buttons;
        }
    }
}
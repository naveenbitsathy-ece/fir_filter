
#include "xparameters.h"
#include "xgpio.h"
#include "xuartps.h"
#include "xstatus.h"
#include "xil_types.h"
#include "xil_printf.h"

/* Hardware configuration */
#define GPIO_DEVICE_ID       XPAR_AXI_GPIO_0_DEVICE_ID

#if defined(XPAR_PS7_UART_1_DEVICE_ID)
    #define UART_DEVICE_ID XPAR_PS7_UART_1_DEVICE_ID
#elif defined(XPAR_XUARTPS_0_DEVICE_ID)
    #define UART_DEVICE_ID XPAR_XUARTPS_0_DEVICE_ID
#else
    #error "UART device ID not found. Check xparameters.h"
#endif

#define GPIO_PS_TO_PL_CHANNEL  1
#define GPIO_PL_TO_PS_CHANNEL  2

/* FIR wrapper GPIO mapping */
#define COEFF_ADDR_SHIFT       16
#define COEFF_WE_MASK          (1U << 18)
#define SAMPLE_VALID_MASK      (1U << 19)
#define RESULT_VALID_MASK      (1U << 16)

#define COEFF_COUNT            4
#define UART_BAUDRATE          115200U
#define TIMEOUT_COUNT          100000000U

static XGpio Gpio;
static XUartPs Uart;

/* Initialize UART */
static int init_uart(void)
{
    XUartPs_Config *cfg;

    cfg = XUartPs_LookupConfig(UART_DEVICE_ID);

    if (cfg == NULL)
        return XST_FAILURE;

    if (XUartPs_CfgInitialize(
            &Uart, cfg, cfg->BaseAddress) != XST_SUCCESS)
        return XST_FAILURE;

    XUartPs_SetOperMode(&Uart, XUARTPS_OPER_MODE_NORMAL);

    if (XUartPs_SetBaudRate(
            &Uart, UART_BAUDRATE) != XST_SUCCESS)
        return XST_FAILURE;

    return XST_SUCCESS;
}

/* Receive exactly len bytes from MATLAB */
static void uart_read_exact(u8 *buf, u32 len)
{
    u32 count = 0;

    while (count < len)
    {
        count += XUartPs_Recv(
            &Uart, buf + count, len - count);
    }
}

/* Transmit exactly len bytes to MATLAB */
static void uart_write_exact(const u8 *buf, u32 len)
{
    u32 count = 0;

    while (count < len)
    {
        count += XUartPs_Send(
            &Uart, (u8 *)(buf + count), len - count);
    }

    while (XUartPs_IsSending(&Uart))
    {
        /* Wait for UART transmission to finish */
    }
}

/* Receive one 16-bit little-endian value */
static u16 receive_word(void)
{
    u8 rx[2];

    uart_read_exact(rx, 2);

    return (u16)rx[0] | ((u16)rx[1] << 8);
}

/* Send one 16-bit little-endian value */
static void send_word(u16 value)
{
    u8 tx[2];

    tx[0] = (u8)(value & 0xFFU);
    tx[1] = (u8)(value >> 8);

    uart_write_exact(tx, 2);
}

/* Load one coefficient into FIR coefficient memory */
static void load_coefficient(u32 address, u16 coefficient)
{
    u32 gpio_value;

    /* Prepare coefficient data and address */
    gpio_value = (u32)coefficient |
                 (address << COEFF_ADDR_SHIFT);

    /* Keep coefficient write enable LOW initially */
    XGpio_DiscreteWrite(
        &Gpio, GPIO_PS_TO_PL_CHANNEL, gpio_value);

    /* Raise coefficient write enable */
    XGpio_DiscreteWrite(
        &Gpio, GPIO_PS_TO_PL_CHANNEL,
        gpio_value | COEFF_WE_MASK);

    /* Complete the write operation */
    XGpio_DiscreteWrite(
        &Gpio, GPIO_PS_TO_PL_CHANNEL, gpio_value);
}

/* Send one input sample and receive its FIR output */
static int process_sample(u16 sample, u16 *result)
{
    u32 timeout;

    /* Place sample on GPIO with sample-valid LOW */
    XGpio_DiscreteWrite(
        &Gpio, GPIO_PS_TO_PL_CHANNEL, (u32)sample);

    /* Raise sample-valid to notify the FIR core */
    XGpio_DiscreteWrite(
        &Gpio, GPIO_PS_TO_PL_CHANNEL,
        (u32)sample | SAMPLE_VALID_MASK);

    /* Wait for FIR output-valid */
    timeout = TIMEOUT_COUNT;

    while ((XGpio_DiscreteRead(
                &Gpio, GPIO_PL_TO_PS_CHANNEL)
                & RESULT_VALID_MASK) == 0U)
    {
        if (--timeout == 0U)
        {
            XGpio_DiscreteWrite(
                &Gpio, GPIO_PS_TO_PL_CHANNEL, (u32)sample);

            return XST_FAILURE;
        }
    }

    xil_printf("FIR result-valid flag: 1\r\n");

    /* Read the 16-bit FIR output */
    *result = (u16)(XGpio_DiscreteRead(
                &Gpio, GPIO_PL_TO_PS_CHANNEL) & 0xFFFFU);

    /* Lower sample-valid to acknowledge the result */
    XGpio_DiscreteWrite(
        &Gpio, GPIO_PS_TO_PL_CHANNEL, (u32)sample);

    /* Wait for FIR output-valid to become LOW */
    timeout = TIMEOUT_COUNT;

    while ((XGpio_DiscreteRead(
                &Gpio, GPIO_PL_TO_PS_CHANNEL)
                & RESULT_VALID_MASK) != 0U)
    {
        if (--timeout == 0U)
            return XST_FAILURE;
    }

    xil_printf("FIR result-valid flag: 0\r\n");

    return XST_SUCCESS;
}

int main(void)
{
    u32 i;
    u16 coefficient;
    u16 sample;
    u16 result;

    /* Initialize AXI GPIO */
    if (XGpio_Initialize(&Gpio, GPIO_DEVICE_ID)
            != XST_SUCCESS)
        return XST_FAILURE;

    /* PS to PL: all GPIO bits are outputs */
    XGpio_SetDataDirection(
        &Gpio, GPIO_PS_TO_PL_CHANNEL, 0x00000000U);

    /* PL to PS: all GPIO bits are inputs */
    XGpio_SetDataDirection(
        &Gpio, GPIO_PL_TO_PS_CHANNEL, 0xFFFFFFFFU);

    /* Start with all control signals LOW */
    XGpio_DiscreteWrite(
        &Gpio, GPIO_PS_TO_PL_CHANNEL, 0U);

    /* Initialize UART */
    if (init_uart() != XST_SUCCESS)
        return XST_FAILURE;

    /*
     * PHASE 1:
     * Receive four coefficients from MATLAB
     * and load them into the FIR coefficient memory.
     */

    for (i = 0; i < COEFF_COUNT; i++)
    {
        coefficient = receive_word();

        load_coefficient(i, coefficient);
    }

    /*
     * PHASE 2:
     * Receive input samples from MATLAB,
     * process them using the FIR core,
     * and return the filtered outputs.
     */

    while (1)
    {
        /* Receive one input sample */
        sample = receive_word();

        /* Process sample using FPGA FIR */
        if (process_sample(sample, &result) != XST_SUCCESS)
        {
            /* Send 0xFFFF to indicate an error */
            send_word(0xFFFFU);
            continue;
        }

        /* Return FIR output to MATLAB */
        send_word(result);
    }

    return 0;
}

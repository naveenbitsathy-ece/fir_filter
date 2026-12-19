
#include "xparameters.h"
#include "xgpio.h"
#include "xuartps.h"
#include "xstatus.h"
#include "xil_types.h"

/* =====================================================
   HARDWARE CONFIGURATION
   ===================================================== */

#define GPIO_DEVICE_ID          XPAR_AXI_GPIO_0_DEVICE_ID

#if defined(XPAR_PS7_UART_1_DEVICE_ID)
    #define UART_DEVICE_ID      XPAR_PS7_UART_1_DEVICE_ID
#elif defined(XPAR_XUARTPS_0_DEVICE_ID)
    #define UART_DEVICE_ID      XPAR_XUARTPS_0_DEVICE_ID
#else
    #error "UART device ID not found. Check xparameters.h"
#endif

#define GPIO_PS_TO_PL_CHANNEL   2
#define GPIO_PL_TO_PS_CHANNEL   1

/* GPIO mapping */

#define COEFF_ADDR_SHIFT        16U
#define COEFF_WE_MASK           (1U << 22)
#define SAMPLE_VALID_MASK       (1U << 23)
#define RESULT_VALID_MASK       (1U << 16)

#define COEFF_COUNT             51U

/* Framed UART session commands */
#define CMD_START_SESSION       0x43U   /* 'C': Load 51 coefficients and clear FIR delay line */
#define CMD_PROCESS_SAMPLE      0x53U   /* 'S': Process one signed 16-bit sample */
#define RSP_SESSION_READY       0x52U   /* 'R': Coefficients loaded and delay line cleared */

#define UART_BAUDRATE           115200U
#define UART_TIMEOUT_COUNT      100000000U
#define GPIO_TIMEOUT_COUNT      100000000U

/* =====================================================
   GLOBAL INSTANCES
   ===================================================== */

static XGpio Gpio;
static XUartPs Uart;


/* =====================================================
   UART INITIALIZATION
   ===================================================== */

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

    /* Drain any stale bytes left in UART RX FIFO */
    {
        u8 dummy;
        while (XUartPs_Recv(&Uart, &dummy, 1U) > 0U)
        {
        }
    }

    return XST_SUCCESS;
}


/* =====================================================
   RECEIVE EXACT NUMBER OF UART BYTES
   ===================================================== */

static int uart_read_exact(u8 *buf, u32 len)
{
    u32 count = 0;
    u32 received;
    u32 timeout;

    while (count < len)
    {
        received = XUartPs_Recv(
            &Uart,
            buf + count,
            len - count
        );

        if (received > 0U)
        {
            count += received;
        }
        else if (count == 0U)
        {
            /* Wait indefinitely for the first byte of a new word */
            continue;
        }
        else
        {
            timeout = UART_TIMEOUT_COUNT;

            while (timeout > 0U)
            {
                received = XUartPs_Recv(
                    &Uart,
                    buf + count,
                    len - count
                );

                if (received > 0U)
                    break;

                timeout--;
            }

            if (received == 0U)
                return XST_FAILURE;

            count += received;
        }
    }

    return XST_SUCCESS;
}


/* =====================================================
   TRANSMIT EXACT NUMBER OF UART BYTES
   ===================================================== */

static int uart_write_exact(const u8 *buf, u32 len)
{
    u32 count = 0;
    u32 sent;
    u32 timeout;

    while (count < len)
    {
        sent = XUartPs_Send(
            &Uart,
            (u8 *)(buf + count),
            len - count
        );

        if (sent == 0U)
        {
            timeout = UART_TIMEOUT_COUNT;

            while (timeout > 0U)
            {
                sent = XUartPs_Send(
                    &Uart,
                    (u8 *)(buf + count),
                    len - count
                );

                if (sent > 0U)
                    break;

                timeout--;
            }

            if (sent == 0U)
                return XST_FAILURE;
        }

        count += sent;
    }

    while (XUartPs_IsSending(&Uart))
    {
        /* Wait for transmission completion */
    }

    return XST_SUCCESS;
}


/* =====================================================
   RECEIVE ONE 16-BIT LITTLE-ENDIAN WORD
   ===================================================== */

static int receive_word(u16 *value)
{
    u8 rx[2];

    if (uart_read_exact(rx, 2U) != XST_SUCCESS)
        return XST_FAILURE;

    *value = (u16)rx[0] | ((u16)rx[1] << 8);

    return XST_SUCCESS;
}


/* =====================================================
   SEND ONE 16-BIT LITTLE-ENDIAN WORD
   ===================================================== */

static int send_word(u16 value)
{
    u8 tx[2];

    tx[0] = (u8)(value & 0xFFU);
    tx[1] = (u8)(value >> 8);

    return uart_write_exact(tx, 2U);
}


/* =====================================================
   LOAD ONE FIR COEFFICIENT
   ===================================================== */

static void load_coefficient(u32 address, u16 coefficient)
{
    u32 gpio_value;

    /* Data + coefficient address */

    gpio_value = (u32)coefficient |
                 (address << COEFF_ADDR_SHIFT);

    /* WE LOW */

    XGpio_DiscreteWrite(
        &Gpio,
        GPIO_PS_TO_PL_CHANNEL,
        gpio_value
    );

    /* WE HIGH */

    XGpio_DiscreteWrite(
        &Gpio,
        GPIO_PS_TO_PL_CHANNEL,
        gpio_value | COEFF_WE_MASK
    );

    /* WE LOW */

    XGpio_DiscreteWrite(
        &Gpio,
        GPIO_PS_TO_PL_CHANNEL,
        gpio_value
    );
}


/* =====================================================
   PROCESS ONE FIR SAMPLE
   ===================================================== */

static int process_sample(u16 sample, u16 *result)
{
    u32 gpio_input;
    u32 timeout;

    /* -----------------------------------------------
       STEP 1: Put sample data on GPIO
       ----------------------------------------------- */

    XGpio_DiscreteWrite(
        &Gpio,
        GPIO_PS_TO_PL_CHANNEL,
        (u32)sample
    );

    /* -----------------------------------------------
       STEP 2: Assert sample_valid (bit 23)
       ----------------------------------------------- */

    XGpio_DiscreteWrite(
        &Gpio,
        GPIO_PS_TO_PL_CHANNEL,
        (u32)sample | SAMPLE_VALID_MASK
    );

    /* -----------------------------------------------
       STEP 3: Wait for FPGA output_valid (bit 16)
       ----------------------------------------------- */

    timeout = GPIO_TIMEOUT_COUNT;

    while (timeout > 0U)
    {
        gpio_input = XGpio_DiscreteRead(
            &Gpio,
            GPIO_PL_TO_PS_CHANNEL
        );

        if ((gpio_input & RESULT_VALID_MASK) != 0U)
            break;

        timeout--;
    }

    if (timeout == 0U)
    {
        /* Lower sample_valid on timeout */

        XGpio_DiscreteWrite(
            &Gpio,
            GPIO_PS_TO_PL_CHANNEL,
            (u32)sample
        );

        return XST_FAILURE;
    }

    /* -----------------------------------------------
       STEP 4: Read 16-bit FIR output
       ----------------------------------------------- */

    gpio_input = XGpio_DiscreteRead(
        &Gpio,
        GPIO_PL_TO_PS_CHANNEL
    );

    *result = (u16)(gpio_input & 0xFFFFU);

    /* -----------------------------------------------
       STEP 5: Lower sample_valid
       ----------------------------------------------- */

    XGpio_DiscreteWrite(
        &Gpio,
        GPIO_PS_TO_PL_CHANNEL,
        (u32)sample
    );

    /* -----------------------------------------------
       STEP 6: Wait for output_valid to become LOW
       ----------------------------------------------- */

    timeout = GPIO_TIMEOUT_COUNT;

    while (timeout > 0U)
    {
        gpio_input = XGpio_DiscreteRead(
            &Gpio,
            GPIO_PL_TO_PS_CHANNEL
        );

        if ((gpio_input & RESULT_VALID_MASK) == 0U)
            return XST_SUCCESS;

        timeout--;
    }

    return XST_FAILURE;
}


/* =====================================================
   FLUSH FPGA FIR DELAY LINE TO ZERO
   ===================================================== */

static int flush_fir_delay_line(void)
{
    u32 i;
    u16 dummy_result;

    for (i = 0U; i < COEFF_COUNT; i++)
    {
        if (process_sample(0U, &dummy_result) != XST_SUCCESS)
            return XST_FAILURE;
    }

    return XST_SUCCESS;
}


/* =====================================================
   START NEW FIR SESSION: LOAD COEFFS & RESET HISTORY
   ===================================================== */

static int start_fir_session(void)
{
    u32 i;
    u16 coefficient;
    u8 ack = (u8)RSP_SESSION_READY;

    for (i = 0U; i < COEFF_COUNT; i++)
    {
        if (receive_word(&coefficient) != XST_SUCCESS)
            return XST_FAILURE;

        load_coefficient(i, coefficient);
    }

    if (flush_fir_delay_line() != XST_SUCCESS)
        return XST_FAILURE;

    return uart_write_exact(&ack, 1U);
}


/* =====================================================
   MAIN PROGRAM
   ===================================================== */

int main(void)
{
    u16 sample;
    u16 result;
    u8 cmd;

    /* -----------------------------------------------
       STEP 1: Initialize GPIO
       ----------------------------------------------- */

    if (XGpio_Initialize(
            &Gpio,
            GPIO_DEVICE_ID) != XST_SUCCESS)
        return XST_FAILURE;

    /* PS to PL: output */

    XGpio_SetDataDirection(
        &Gpio,
        GPIO_PS_TO_PL_CHANNEL,
        0x00000000U
    );

    /* PL to PS: input */

    XGpio_SetDataDirection(
        &Gpio,
        GPIO_PL_TO_PS_CHANNEL,
        0xFFFFFFFFU
    );

    /* Initialize GPIO outputs to zero */

    XGpio_DiscreteWrite(
        &Gpio,
        GPIO_PS_TO_PL_CHANNEL,
        0U
    );

    /* -----------------------------------------------
       STEP 2: Initialize UART
       ----------------------------------------------- */

    if (init_uart() != XST_SUCCESS)
        return XST_FAILURE;

    /* -----------------------------------------------
       STEP 3: Handle session initialization and sample requests
       ----------------------------------------------- */

    while (1)
    {
        /* Wait for packet command byte ('C' or 'S') */

        if (uart_read_exact(&cmd, 1U) != XST_SUCCESS)
            continue;

        if (cmd == (u8)CMD_START_SESSION)
        {
            if (start_fir_session() != XST_SUCCESS)
                continue;
        }
        else if (cmd == (u8)CMD_PROCESS_SAMPLE)
        {
            /* Receive sample from MATLAB */

            if (receive_word(&sample) != XST_SUCCESS)
                continue;

            /* Process sample using FPGA FIR */

            if (process_sample(sample, &result) != XST_SUCCESS)
            {
                /* Error indication */

                (void)send_word(0xFFFFU);
                continue;
            }

            /* Send FIR output to MATLAB */

            if (send_word(result) != XST_SUCCESS)
                continue;
        }
    }

    return XST_SUCCESS;
}

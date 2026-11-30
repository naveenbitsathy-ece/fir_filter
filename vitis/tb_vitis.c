/* tb_vitis.c
 *
 * Software testbench for FIR Vitis communication logic.
 * No FPGA or Xilinx libraries required.
 * Compile using GCC.
 */

#include <stdio.h>
#include <stdint.h>
#include <string.h>

/* =====================================================
   MOCK XILINX TYPES AND DRIVERS
   ===================================================== */

typedef uint8_t  u8;
typedef uint16_t u16;
typedef uint32_t u32;

#define XST_SUCCESS  0
#define XST_FAILURE  1

#define GPIO_PS_TO_PL_CHANNEL  1
#define GPIO_PL_TO_PS_CHANNEL  2

#define COEFF_ADDR_SHIFT      16
#define COEFF_WE_MASK         (1U << 18)
#define SAMPLE_VALID_MASK     (1U << 19)
#define RESULT_VALID_MASK     (1U << 16)

#define COEFF_COUNT  4
#define SAMPLE_COUNT 10

typedef struct {
    int dummy;
} XGpio;

typedef struct {
    int dummy;
} XUartPs;

/* =====================================================
   DUMMY TEST DATA
   ===================================================== */

/* Coefficients sent by MATLAB */
static const u16 test_coefficients[COEFF_COUNT] = {
    12, 15022, 15022, 1362
};

/* Input samples sent by MATLAB */
static const u16 test_samples[SAMPLE_COUNT] = {
    2000, 3043, 3044, 2156, 1548,
    2059, 3235, 3846, 3297, 2311
};

#define FIR_TAPS 4

static int16_t mock_coeff[FIR_TAPS] = {0};
static int16_t mock_history[FIR_TAPS - 1] = {0};
static int16_t mock_output = 0;

static int16_t signed_word(u16 value)
{
    if (value <= INT16_MAX)
    {
        return (int16_t)value;
    }

    return (int16_t)(-(int32_t)(UINT16_MAX - value + 1U));
}

/* Simulate FIR calculation inside the dummy FPGA */
static int16_t mock_fir_process(int16_t input)
{
    int64_t accumulator = 0;
    int64_t scaled_result;
    int i;

    for (i = 0; i < FIR_TAPS; i++)
    {
        int16_t tap_sample;

        tap_sample = (i == 0) ? input : mock_history[i - 1];
        accumulator += (int64_t)tap_sample * mock_coeff[i];
    }

    /* Match an arithmetic right shift, including for negative sums. */
    if (accumulator >= 0)
    {
        scaled_result = accumulator / 32768;
    }
    else
    {
        scaled_result = -(((-accumulator) + 32767) / 32768);
    }

    for (i = FIR_TAPS - 2; i > 0; i--)
    {
        mock_history[i] = mock_history[i - 1];
    }
    mock_history[0] = input;

    return signed_word((u16)scaled_result);
}

/* =====================================================
   MOCK UART
   ===================================================== */

#define UART_RX_BUFFER_SIZE 128
#define UART_TX_BUFFER_SIZE 128

static u8 uart_rx_buffer[UART_RX_BUFFER_SIZE];
static u8 uart_tx_buffer[UART_TX_BUFFER_SIZE];

static unsigned uart_rx_length = 0;
static unsigned uart_rx_position = 0;
static unsigned uart_tx_length = 0;

static void mock_uart_load_word(u16 value)
{
    uart_rx_buffer[uart_rx_length++] =
        (u8)(value & 0xFF);

    uart_rx_buffer[uart_rx_length++] =
        (u8)(value >> 8);
}

static unsigned mock_uart_receive(
    u8 *buffer, unsigned length)
{
    unsigned available;
    unsigned count;

    available = uart_rx_length - uart_rx_position;

    count = (length < available)
          ? length : available;

    memcpy(
        buffer,
        &uart_rx_buffer[uart_rx_position],
        count
    );

    uart_rx_position += count;

    return count;
}

static unsigned mock_uart_send(
    const u8 *buffer, unsigned length)
{
    memcpy(
        &uart_tx_buffer[uart_tx_length],
        buffer,
        length
    );

    uart_tx_length += length;

    return length;
}

/* =====================================================
   MOCK GPIO / FPGA
   ===================================================== */

static u32 gpio_output = 0;
static u32 gpio_input  = 0;

static u32 previous_gpio_output = 0;

static u16 captured_coefficients[COEFF_COUNT];
static u16 captured_samples[SAMPLE_COUNT];
static int16_t calculated_outputs[SAMPLE_COUNT];

static unsigned coefficient_write_count = 0;
static unsigned sample_capture_count = 0;

static unsigned fpga_output_index = 0;

static int coefficient_address_error = 0;
static int sample_capture_error = 0;

static void mock_gpio_write(u32 value)
{
    unsigned address;

    gpio_output = value;

    /* Detect coefficient write-enable rising edge */
    if ((value & COEFF_WE_MASK) &&
        !(previous_gpio_output & COEFF_WE_MASK))
    {
        address =
            (value >> COEFF_ADDR_SHIFT) & 0x3U;

        if (address >= COEFF_COUNT)
        {
            coefficient_address_error = 1;
        }
        else
        {
            captured_coefficients[address] =
                (u16)(value & 0xFFFFU);
            mock_coeff[address] =
                signed_word((u16)(value & 0xFFFFU));

            coefficient_write_count++;
        }
    }

    /* Detect sample-valid rising edge */
    if ((value & SAMPLE_VALID_MASK) &&
        !(previous_gpio_output & SAMPLE_VALID_MASK))
    {
        if (sample_capture_count < SAMPLE_COUNT)
        {
            captured_samples[sample_capture_count] =
                (u16)(value & 0xFFFFU);

            sample_capture_count++;
        }
        else
        {
            sample_capture_error = 1;
        }

        mock_output = mock_fir_process(
            signed_word((u16)(value & 0xFFFFU)));

        /* Simulate FPGA completing the FIR operation */
        if (fpga_output_index < SAMPLE_COUNT)
        {
            calculated_outputs[fpga_output_index] = mock_output;
            gpio_input = (u16)mock_output | RESULT_VALID_MASK;

            fpga_output_index++;
        }
    }

    /* Sample-valid falling edge: FPGA clears output-valid */
    if (!(value & SAMPLE_VALID_MASK) &&
        (previous_gpio_output & SAMPLE_VALID_MASK))
    {
        gpio_input &= ~RESULT_VALID_MASK;
    }

    previous_gpio_output = value;
}

static u32 mock_gpio_read(void)
{
    return gpio_input;
}

/* =====================================================
   UART FUNCTIONS USED BY THE TESTED LOGIC
   ===================================================== */

static void uart_read_exact(u8 *buffer, u32 length)
{
    u32 count = 0;

    while (count < length)
    {
        count += mock_uart_receive(
            buffer + count,
            length - count
        );
    }
}

static void uart_write_exact(const u8 *buffer, u32 length)
{
    u32 count = 0;

    while (count < length)
    {
        count += mock_uart_send(
            buffer + count,
            length - count
        );
    }
}

static u16 receive_word(void)
{
    u8 rx[2];

    uart_read_exact(rx, 2);

    return (u16)rx[0] | ((u16)rx[1] << 8);
}

static void send_word(u16 value)
{
    u8 tx[2];

    tx[0] = (u8)(value & 0xFFU);
    tx[1] = (u8)(value >> 8);

    uart_write_exact(tx, 2);
}

/* =====================================================
   FIR COEFFICIENT LOADING LOGIC
   ===================================================== */

static void load_coefficient(
    u32 address, u16 coefficient)
{
    u32 gpio_value;

    gpio_value = (u32)coefficient |
                 (address << COEFF_ADDR_SHIFT);

    /* WE LOW */
    mock_gpio_write(gpio_value);

    /* WE HIGH */
    mock_gpio_write(
        gpio_value | COEFF_WE_MASK);

    /* WE LOW */
    mock_gpio_write(gpio_value);
}

/* =====================================================
   FIR SAMPLE PROCESSING LOGIC
   ===================================================== */

static int process_sample(
    u16 sample, u16 *result)
{
    u32 timeout;

    /* Sample-valid LOW */
    mock_gpio_write((u32)sample);

    /* Sample-valid HIGH */
    mock_gpio_write(
        (u32)sample | SAMPLE_VALID_MASK);

    /* Wait for FPGA result-valid */
    timeout = 100000000U;

    while ((mock_gpio_read() &
            RESULT_VALID_MASK) == 0U)
    {
        if (--timeout == 0U)
        {
            mock_gpio_write((u32)sample);
            return XST_FAILURE;
        }
    }

    /* Read FPGA output */
    *result = (u16)(
        mock_gpio_read() & 0xFFFFU
    );

    /* Sample-valid LOW */
    mock_gpio_write((u32)sample);

    /* Wait for FPGA to clear result-valid */
    timeout = 100000000U;

    while ((mock_gpio_read() &
            RESULT_VALID_MASK) != 0U)
    {
        if (--timeout == 0U)
            return XST_FAILURE;
    }

    return XST_SUCCESS;
}

/* =====================================================
   TEST CHECK FUNCTIONS
   ===================================================== */

static unsigned tests_passed = 0;
static unsigned tests_failed = 0;

static void check(
    const char *description,
    int condition)
{
    if (condition)
    {
        printf("[PASS] %s\n", description);
        tests_passed++;
    }
    else
    {
        printf("[FAIL] %s\n", description);
        tests_failed++;
    }
}

/* =====================================================
   MAIN TEST
   ===================================================== */

int main(void)
{
    unsigned i;
    u16 coefficient;
    u16 sample;
    u16 result;

    printf("\n");
    printf("=====================================\n");
    printf(" FIR VITIS SOFTWARE TESTBENCH\n");
    printf("=====================================\n\n");

    /* ---------------------------------
       Prepare dummy MATLAB UART stream
       --------------------------------- */

    printf("[SETUP] Loading dummy MATLAB data...\n");

    /* MATLAB sends four coefficients first */
    for (i = 0; i < COEFF_COUNT; i++)
    {
        mock_uart_load_word(
            test_coefficients[i]
        );
    }

    /* Then MATLAB sends ten input samples */
    for (i = 0; i < SAMPLE_COUNT; i++)
    {
        mock_uart_load_word(
            test_samples[i]
        );
    }

    printf("[SETUP] Dummy UART stream loaded.\n\n");

    /* ---------------------------------
       TEST 1: Coefficient reception
       --------------------------------- */

    printf("TEST 1: Coefficient reception\n");

    for (i = 0; i < COEFF_COUNT; i++)
    {
        coefficient = receive_word();

        check(
            "Coefficient UART reception",
            coefficient == test_coefficients[i]
        );

        load_coefficient(i, coefficient);
    }

    check(
        "Four coefficients written",
        coefficient_write_count == COEFF_COUNT
    );

    check(
        "Coefficient addresses are valid",
        coefficient_address_error == 0
    );

    for (i = 0; i < COEFF_COUNT; i++)
    {
        check(
            "Coefficient stored correctly",
            captured_coefficients[i] ==
            test_coefficients[i]
        );
    }

    printf("\nLoaded FIR coefficients (Q15):\n");
    for (i = 0; i < COEFF_COUNT; i++)
    {
        printf("  Coeff[%u]: %d\n",
               i, signed_word(captured_coefficients[i]));
    }

    printf("\n");

    /* ---------------------------------
       TEST 2: Sample processing
       --------------------------------- */

    printf("TEST 2: Sample reception and processing\n");

    for (i = 0; i < SAMPLE_COUNT; i++)
    {
        sample = receive_word();

        check(
            "Input sample UART reception",
            sample == test_samples[i]
        );

        if (process_sample(sample, &result)
                != XST_SUCCESS)
        {
            printf("[FAIL] Sample processing timeout\n");
            tests_failed++;
            continue;
        }

        check(
            "FPGA output reception",
            result == (u16)calculated_outputs[i]
        );

        send_word(result);
    }

    printf("\n%-12s %-16s %-12s\n",
           "Sample No.", "Input Sample", "FIR Output");
    for (i = 0; i < sample_capture_count; i++)
    {
        printf("%-12u %-16d %-12d\n",
               i,
               signed_word(captured_samples[i]),
               calculated_outputs[i]);
    }

    check(
        "All ten samples captured by GPIO",
        sample_capture_count == SAMPLE_COUNT
    );

    check(
        "No sample capture overflow",
        sample_capture_error == 0
    );

    check(
        "GPIO sample data matches MATLAB data",
        memcmp(
            captured_samples,
            test_samples,
            sizeof(test_samples)
        ) == 0
    );

    check(
        "All output bytes transmitted",
        uart_tx_length == SAMPLE_COUNT * 2
    );

    /* ---------------------------------
       TEST 3: UART output bytes
       --------------------------------- */

    printf("\nTEST 3: UART output transmission\n");

    for (i = 0; i < SAMPLE_COUNT; i++)
    {
        u16 transmitted;

        transmitted =
            (u16)uart_tx_buffer[2*i] |
            ((u16)uart_tx_buffer[2*i+1] << 8);

        check(
            "UART result matches expected output",
            transmitted == (u16)calculated_outputs[i]
        );
    }

    /* ---------------------------------
       FINAL REPORT
       --------------------------------- */

    printf("\n");
    printf("=====================================\n");
    printf(" TEST SUMMARY\n");
    printf("=====================================\n");
    printf("Total samples processed: %u\n", sample_capture_count);
    printf("Tests passed : %u\n", tests_passed);
    printf("Tests failed : %u\n", tests_failed);

    if (tests_failed == 0)
    {
        printf("\nRESULT: ALL TESTS PASSED!\n");
    }
    else
    {
        printf("\nRESULT: TEST FAILED!\n");
    }

    printf("=====================================\n");

    return (tests_failed == 0) ? 0 : 1;
}
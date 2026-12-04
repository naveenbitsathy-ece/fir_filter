
`timescale 1ns/1ps

module tb_fir_filter;

    parameter N             = 4;
    parameter DATA_WIDTH    = 16;
    parameter COEFF_WIDTH   = 16;
    parameter ACC_WIDTH     = 40;
    parameter COEFF_FRAC_BITS = 15;
    parameter ADDR_WIDTH    = 2;
    parameter SAMPLE_COUNT  = 8;

    reg clk;
    reg rst_n;

    reg signed [DATA_WIDTH-1:0] in_data;
    reg in_valid;
    wire in_ready;

    reg coeff_we;
    reg [ADDR_WIDTH-1:0] coeff_addr;
    reg signed [COEFF_WIDTH-1:0] coeff_data;

    wire signed [DATA_WIDTH-1:0] out_data;
    wire out_valid;

    integer errors;
    integer sample_count;
    integer i;

    // Edit these values to change the stimulus sent to the DUT.
    reg signed [COEFF_WIDTH-1:0] coefficients [0:N-1];
    reg signed [DATA_WIDTH-1:0] input_samples [0:SAMPLE_COUNT-1];

    reg signed [DATA_WIDTH-1:0] reference_history [0:N-2];
    reg signed [DATA_WIDTH-1:0] calculated_output;
    reg signed [63:0] reference_accumulator;

    // DUT instantiation
    fir_filter #(
        .N(N),
        .DATA_WIDTH(DATA_WIDTH),
        .COEFF_WIDTH(COEFF_WIDTH),
        .ACC_WIDTH(ACC_WIDTH),
        .COEFF_FRAC_BITS(COEFF_FRAC_BITS),
        .ADDR_WIDTH(ADDR_WIDTH)
    ) dut (
        .clk(clk),
        .rst_n(rst_n),

        .in_data(in_data),
        .in_valid(in_valid),
        .in_ready(in_ready),

        .coeff_we(coeff_we),
        .coeff_addr(coeff_addr),
        .coeff_data(coeff_data),

        .out_data(out_data),
        .out_valid(out_valid)
    );

    // Clock generation: 100 MHz
    always #5 clk = ~clk;

    // Load FIR coefficient
    task load_coefficient;
        input [ADDR_WIDTH-1:0] address;
        input signed [COEFF_WIDTH-1:0] value;
        begin
            @(negedge clk);
            coeff_we   = 1'b1;
            coeff_addr = address;
            coeff_data = value;

            @(negedge clk);
            coeff_we = 1'b0;
        end
    endtask

    // Calculate the expected FIR result from the editable stimulus.
    task calculate_reference;
        input signed [DATA_WIDTH-1:0] sample;
        integer tap;
        reg signed [DATA_WIDTH-1:0] tap_sample;
        reg signed [63:0] sample_extended;
        reg signed [63:0] coefficient_extended;
        reg signed [63:0] product_term;
        begin
            reference_accumulator = 0;

            for (tap = 0; tap < N; tap = tap + 1) begin
                if (tap == 0)
                    tap_sample = sample;
                else
                    tap_sample = reference_history[tap-1];

                sample_extended =
                    {{(64-DATA_WIDTH){tap_sample[DATA_WIDTH-1]}},
                      tap_sample};
                coefficient_extended =
                    {{(64-COEFF_WIDTH){coefficients[tap][COEFF_WIDTH-1]}},
                      coefficients[tap]};
                product_term = sample_extended * coefficient_extended;
                reference_accumulator =
                    reference_accumulator + product_term;

                $display("    Tap %0d: sample=%0d coeff=%0d product=%0d accumulated=%0d",
                         tap, tap_sample, coefficients[tap],
                         product_term, reference_accumulator);
            end

            calculated_output =
                reference_accumulator >>> COEFF_FRAC_BITS;

            for (tap = N-2; tap > 0; tap = tap - 1)
                reference_history[tap] =
                    reference_history[tap-1];

            reference_history[0] = sample;
        end
    endtask

    // Apply one input sample, observe the DUT MAC, and check its result.
    task send_sample;
        input signed [DATA_WIDTH-1:0] sample;
        begin
            @(negedge clk);
            in_data  = sample;
            in_valid = 1'b1;

            // The first clock accepts the sample into sample_reg.
            @(posedge clk);
            @(negedge clk);
            #1;

            calculate_reference(sample);

            $display("  DUT internal: sample_reg=%0d acc_next=%0d",
                     dut.sample_reg, $signed(dut.acc_next));

            if ($signed(dut.acc_next) !==
                $signed(reference_accumulator[ACC_WIDTH-1:0])) begin
                $display("FAIL | Sample %0d | DUT accumulator does not match reference",
                         sample_count);
                errors = errors + 1;
            end

            // The next clock performs the DUT calculation and asserts out_valid.
            @(posedge clk);
            #1;
            if (out_valid) begin
                if (out_data === calculated_output) begin
                    $display("PASS | Sample %0d | Input = %0d | Output = %0d",
                             sample_count, sample, out_data);
                end
                else begin
                    $display("FAIL | Sample %0d | Expected = %0d | Got = %0d",
                             sample_count, calculated_output, out_data);
                    errors = errors + 1;
                end
            end
            else begin
                $display("FAIL | Sample %0d | out_valid not asserted",
                         sample_count);
                errors = errors + 1;
            end

            sample_count = sample_count + 1;

            // Lower in_valid to acknowledge the DUT result.
            @(negedge clk);
            in_valid = 1'b0;
            @(posedge clk);
            #1;
        end
    endtask

    initial begin

        $dumpfile("fir_waveform.vcd");
        $dumpvars(0, tb_fir_filter);

        clk          = 0;
        rst_n        = 0;
        in_data      = 0;
        in_valid     = 0;
        coeff_we     = 0;
        coeff_addr   = 0;
        coeff_data   = 0;
        errors       = 0;
        sample_count = 0;

        // Change these coefficients and samples to try different inputs.
        coefficients[0] = 16'sd1362;
        coefficients[1] = 16'sd15022;
        coefficients[2] = 16'sd15022;
        coefficients[3] = 16'sd1362;

        input_samples[0] = 16'sd16384;
        input_samples[1] = 16'sd1900;
        input_samples[2] = 16'sd2020;
        input_samples[3] = 16'sd2000;
        input_samples[4] = 16'sd1900;
        input_samples[5] = 16'sd2007;
        input_samples[6] = 16'sd2008;
        input_samples[7] = 16'sd2009;

        for (i = 0; i < N-1; i = i + 1)
            reference_history[i] = 0;

        // Reset
        repeat(3) @(negedge clk);
        rst_n = 1'b1;

        $display("\nLoading FIR coefficients into DUT...");
        for (i = 0; i < N; i = i + 1) begin
            $display("  Coeff[%0d] = %0d", i, coefficients[i]);
            load_coefficient(i, coefficients[i]);
        end

        $display("\nRunning %0d manually editable input samples...\n",
                 SAMPLE_COUNT);
        for (i = 0; i < SAMPLE_COUNT; i = i + 1) begin
            $display("\nSample %0d | Input = %0d",
                     i, input_samples[i]);
            send_sample(input_samples[i]);
        end

        // Simulation summary
        $display("\n================================");
        $display("       FIR SIMULATION REPORT");
        $display("================================");
        $display("Total samples tested : %0d", sample_count);
        $display("Total errors         : %0d", errors);

        if (errors == 0)
            $display("RESULT: ALL TESTS PASSED");
        else
            $display("RESULT: TEST FAILED");

        $display("================================\n");

        $finish;
    end

endmodule

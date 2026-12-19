
clc;
clear;
close all;

%% =========================================================
% 1. DDS FREQUENCY SWEEP CONFIGURATION
% ==========================================================

Fs = 1000;                 % Sampling frequency (Hz)

START_FREQ = 100;           % Starting frequency (Hz)
STOP_FREQ  = 500;          % Ending frequency (Hz)
FREQ_STEP  = 10;           % Frequency increment (Hz)

AMPLITUDE = 1000;          % Peak amplitude
SAMPLES_PER_FREQ = 256;     % Samples for each frequency

freq_list = START_FREQ:FREQ_STEP:STOP_FREQ;

NUM_FREQS = length(freq_list);
TOTAL_SAMPLES = NUM_FREQS * SAMPLES_PER_FREQ;

fprintf('\n========== FIR FREQUENCY SWEEP ==========\n');
fprintf('Sampling Frequency : %d Hz\n', Fs);
fprintf('Start Frequency    : %d Hz\n', START_FREQ);
fprintf('Stop Frequency     : %d Hz\n', STOP_FREQ);
fprintf('Frequency Step     : %d Hz\n', FREQ_STEP);
fprintf('Number of Frequencies: %d\n', NUM_FREQS);
fprintf('Samples per Frequency: %d\n', SAMPLES_PER_FREQ);
fprintf('Total Samples        : %d\n', TOTAL_SAMPLES);



%% =========================================================
% 2. FIR COEFFICIENT GENERATION
% ==========================================================

NUM_TAPS = 51;
Fc = 209;                   % Tuned so -3 dB cutoff occurs at 100 Hz for 51-tap Hamming window
fprintf('Cutoff frequency : %d Hz\n', Fc);

B = 16;
Q = 2^(B-1);

if Fc <= 0 || Fc >= Fs/2
    error('Cutoff frequency must be between 0 and Fs/2.');
end

h = zeros(1, NUM_TAPS);

M = (NUM_TAPS - 1)/2;

for k = 0:NUM_TAPS-1

    n = k - M;

    % Ideal low-pass impulse response
    if n == 0
        hd = 2*Fc/Fs;
    else
        hd = sin(2*pi*Fc/Fs*n) / (pi*n);
    end

    % Hamming window
    w = 0.54 - 0.46*cos(2*pi*k/(NUM_TAPS-1));

    h(k+1) = hd*w;

end

% Normalize coefficients
h = h/sum(h);

% Convert floating-point coefficients to Q15
h_fixed = round(h*Q);

% Check coefficients
if any(isnan(h)) || any(isinf(h))
    error('Invalid FIR coefficients detected.');
end

if any(h_fixed > 32767) || any(h_fixed < -32768)
    error('A coefficient is outside the signed 16-bit range.');
end

fprintf('\n========== FIR COEFFICIENTS ==========\n');

for k = 1:NUM_TAPS
    fprintf('h(%d) = %.8f, Q15 = %d\n', ...
        k, h(k), h_fixed(k));
end

fprintf('\nSum of floating coefficients = %.10f\n', sum(h));
fprintf('Sum of Q15 coefficients = %d\n', sum(h_fixed));


%% =========================================================
% 3. DDS INPUT SIGNAL GENERATION
% ==========================================================

% Store all frequency blocks in one continuous sample sequence.
samples_all = zeros(TOTAL_SAMPLES, 1);

% Store the generated signal for each frequency.
input_signal = zeros(TOTAL_SAMPLES, 1);

frequency_index = zeros(TOTAL_SAMPLES, 1);

position = 1;

for f = 1:NUM_FREQS

    current_freq = freq_list(f);

    % Time vector for this frequency block
    n = (0:SAMPLES_PER_FREQ-1)';
    t = n/Fs;

    % DDS-style digital sine generation
    x = AMPLITUDE*sin(2*pi*current_freq*t);

    % Convert to signed integer samples
    x = round(x);

    % Store samples
    block_indices = position:position+SAMPLES_PER_FREQ-1;

    samples_all(block_indices) = x;
    input_signal(block_indices) = x;
    frequency_index(block_indices) = current_freq;

    position = position + SAMPLES_PER_FREQ;

end

% Convert to signed 16-bit samples
samples_all = int16(samples_all);

fprintf('\nDDS signal generation completed.\n');


%% =========================================================
% 4. MATLAB FLOATING-POINT AND FIXED-POINT REFERENCE
% ==========================================================

matlab_float_output = zeros(TOTAL_SAMPLES, 1);
matlab_fixed_output = zeros(TOTAL_SAMPLES, 1);

% Continuous FIR history, matching continuous FPGA processing
x_history = zeros(NUM_TAPS, 1);

for k = 1:TOTAL_SAMPLES

    % Shift input history
    x_history = [double(samples_all(k)); ...
                 x_history(1:NUM_TAPS-1)];

    acc_float = 0;
    acc_fixed = 0;

    for j = 1:NUM_TAPS

        acc_float = acc_float + h(j)*x_history(j);

        acc_fixed = acc_fixed + ...
            double(h_fixed(j))*x_history(j);

    end

    % Floating-point result
    matlab_float_output(k) = acc_float;

    % Q15 scaling: arithmetic right shift equivalent
    temp = floor(acc_fixed/Q);

    % Wrap result to signed 16-bit range
    temp = mod(temp + 32768, 65536) - 32768;

    matlab_fixed_output(k) = temp;

end

fprintf('MATLAB reference calculation completed.\n');


%% =========================================================
% 5. UART CONFIGURATION
% ==========================================================

COM_PORT = 'COM3';
BAUD_RATE = 115200;

existing_ports = instrfind('Port', COM_PORT);
if ~isempty(existing_ports)
    fclose(existing_ports);
    delete(existing_ports);
end

sp = serial(COM_PORT, ...
    'BaudRate', BAUD_RATE, ...
    'DataBits', 8, ...
    'StopBits', 1, ...
    'Parity', 'none', ...
    'Timeout', 5);

sp.InputBufferSize = 4096;
sp.OutputBufferSize = 4096;

fprintf('\nOpening UART port %s...\n', COM_PORT);

fopen(sp);

flushinput(sp);
flushoutput(sp);

fprintf('UART connected successfully.\n');


%% =========================================================
% 6. SEND FIR COEFFICIENTS TO FPGA
% ==========================================================

fprintf('\nSending FIR coefficients to FPGA...\n');

% Notify Vitis to start a new FIR session (load coefficients + clear delay line)
fwrite(sp, uint8('C'), 'uint8');

for k = 1:NUM_TAPS

    % Preserve signed 16-bit coefficient bit pattern
    coeff_word = int16(h_fixed(k));

    coeff_bytes = typecast(coeff_word, 'uint8');

    % Little-endian transmission
    fwrite(sp, coeff_bytes, 'uint8');

    fprintf('Coefficient %d sent: %d\n', ...
        k, h_fixed(k));

end

% Wait for Vitis acknowledgement that coefficients are loaded and delay line is cleared
start_wait = tic;

while sp.BytesAvailable < 1

    if toc(start_wait) > 5
        fclose(sp);
        delete(sp);
        error('UART timeout waiting for FPGA session acknowledgement.');
    end

end

session_ack = fread(sp, 1, 'uint8');

if isempty(session_ack) || session_ack(1) ~= uint8('R')
    fclose(sp);
    delete(sp);
    error('Unexpected FPGA session acknowledgement received.');
end

fprintf('All coefficients transmitted and FPGA FIR history cleared.\n');


%% =========================================================
% 7. SEND SAMPLES AND RECEIVE FPGA OUTPUT
% ==========================================================

fpga_output = zeros(TOTAL_SAMPLES, 1);

fprintf('\nStarting FPGA frequency sweep...\n');

for k = 1:TOTAL_SAMPLES
fprintf('Sending sample %d: %d\n', k, samples_all(k));
drawnow;
    % Get current input sample
    sample_word = int16(samples_all(k));

    % Convert to two little-endian bytes
    sample_bytes = typecast(sample_word, 'uint8');

    % Send sample command ('S') followed by 2-byte signed 16-bit sample
    fwrite(sp, [uint8('S'), sample_bytes], 'uint8');

    % Wait for two output bytes
    start_wait = tic;

    while sp.BytesAvailable < 2

        if toc(start_wait) > 5
            fclose(sp);
            delete(sp);
            error('UART timeout while waiting for FPGA output.');
        end

    end

    % Read FPGA output bytes
    received_bytes = fread(sp, 2, 'uint8');

    if length(received_bytes) ~= 2
        fclose(sp);
        delete(sp);
        error('Incomplete FPGA output received.');
    end

    % Reconstruct unsigned 16-bit word
    output_unsigned = uint16(received_bytes(1)) + ...
        bitshift(uint16(received_bytes(2)), 8);

    % Convert to signed 16-bit value
    if output_unsigned >= 32768
        output_signed = double(output_unsigned) - 65536;
    else
        output_signed = double(output_unsigned);
    end

    fpga_output(k) = output_signed;

    % Display progress
    if mod(k, 256) == 0

        block_number = ceil(k/SAMPLES_PER_FREQ);

        fprintf('Frequency block %d/%d completed. ', ...
            block_number, NUM_FREQS);

        fprintf('Samples received: %d/%d\n', ...
            k, TOTAL_SAMPLES);

    end


end

% Close UART
fclose(sp);
delete(sp);
clear sp;

fprintf('\nUART communication completed.\n');


%% =========================================================
% 8. MATLAB AND FPGA OUTPUT COMPARISON
% ==========================================================

error_signal = matlab_fixed_output - fpga_output;

absolute_error = abs(error_signal);

mismatch_count = sum(error_signal ~= 0);

max_error = max(absolute_error);

mean_error = mean(absolute_error);

fprintf('\n========== FPGA COMPARISON ==========\n');

fprintf('Total Samples       : %d\n', TOTAL_SAMPLES);
fprintf('Mismatch Count      : %d\n', mismatch_count);
fprintf('Maximum Error       : %f\n', max_error);
fprintf('Mean Absolute Error : %f\n', mean_error);


%% =========================================================
% 9. FREQUENCY RESPONSE CALCULATION
% ==========================================================

% Ignore the first 50 samples of every block (NUM_TAPS - 1).
% This eliminates the 51-tap FIR transient at block boundaries.

SETTLING_SAMPLES = 50;

input_amplitude = zeros(NUM_FREQS, 1);
matlab_amplitude = zeros(NUM_FREQS, 1);
fpga_amplitude = zeros(NUM_FREQS, 1);

gain_matlab = zeros(NUM_FREQS, 1);
gain_fpga = zeros(NUM_FREQS, 1);

gain_matlab_db = zeros(NUM_FREQS, 1);
gain_fpga_db = zeros(NUM_FREQS, 1);

for f = 1:NUM_FREQS

    first_index = (f-1)*SAMPLES_PER_FREQ + 1;
    last_index = f*SAMPLES_PER_FREQ;

    % Remove initial settling samples
    measurement_indices = ...
        (first_index + SETTLING_SAMPLES):last_index;

    x_meas = double(input_signal(measurement_indices));

    y_matlab = matlab_fixed_output(measurement_indices);

    y_fpga = fpga_output(measurement_indices);

    % Known-frequency sinusoidal least-squares fit.
    % Model: y = DC + a*sin(wt) + b*cos(wt)

    current_freq = freq_list(f);

    n_meas = (SETTLING_SAMPLES:SAMPLES_PER_FREQ-1)';

    t_meas = n_meas/Fs;

    w = 2*pi*current_freq;

    fit_matrix = [ones(length(t_meas),1), ...
                  sin(w*t_meas), ...
                  cos(w*t_meas)];

    % Input amplitude
    input_fit = fit_matrix \ x_meas;

    input_amplitude(f) = ...
        sqrt(input_fit(2)^2 + input_fit(3)^2);

    % MATLAB fixed-point output amplitude
    matlab_fit = fit_matrix \ y_matlab;

    matlab_amplitude(f) = ...
        sqrt(matlab_fit(2)^2 + matlab_fit(3)^2);

    % FPGA output amplitude
    fpga_fit = fit_matrix \ y_fpga;

    fpga_amplitude(f) = ...
        sqrt(fpga_fit(2)^2 + fpga_fit(3)^2);

    % Gain
    gain_matlab(f) = ...
        matlab_amplitude(f)/input_amplitude(f);

    gain_fpga(f) = ...
        fpga_amplitude(f)/input_amplitude(f);

    % Convert gain to dB
    gain_matlab_db(f) = 20*log10(max(gain_matlab(f), eps));

    gain_fpga_db(f) = 20*log10(max(gain_fpga(f), eps));

end

fprintf('\nFrequency response calculation completed.\n');


%% FPGA OUTPUT FREQUENCY MEASUREMENT

fpga_output_frequency = zeros(NUM_FREQS, 1);

for k = 1:NUM_FREQS

    % Extract samples belonging to this frequency
    start_idx = (k-1)*SAMPLES_PER_FREQ + SETTLING_SAMPLES + 1;
    end_idx = k*SAMPLES_PER_FREQ;

    x = double(fpga_output(start_idx:end_idx));

    % Remove DC component
    x = x - mean(x);

    % Apply Hann window
    N = length(x);
    window = 0.5 - 0.5*cos(2*pi*(0:N-1)'/(N-1));
    x = x .* window;

    % Zero-padded FFT
    NFFT = 16 * 2^nextpow2(N);
    X = abs(fft(x, NFFT));

    % Positive frequency spectrum
    X = X(1:NFFT/2+1);

    % Ignore DC
    [~, peak_idx] = max(X(2:end));
    peak_idx = peak_idx + 1;

    % Parabolic peak interpolation
    if peak_idx > 1 && peak_idx < length(X)

        alpha = log(X(peak_idx-1) + eps);
        beta  = log(X(peak_idx) + eps);
        gamma = log(X(peak_idx+1) + eps);

        p = 0.5*(alpha-gamma)/(alpha-2*beta+gamma);

    else
        p = 0;
    end

    fpga_output_frequency(k) = ...
        (peak_idx - 1 + p)*Fs/NFFT;

end
%% =========================================================
% 10. FREQUENCY RESPONSE TABLE
% ==========================================================

frequency_summary = [freq_list(:), ...
                     input_amplitude, ...
                     matlab_amplitude, ...
                     fpga_amplitude, ...
                     fpga_output_frequency, ...
                     gain_matlab, ...
                     gain_fpga, ...
                     gain_matlab_db, ...
                     gain_fpga_db];

fprintf('\n========== FREQUENCY RESPONSE ==========\n');

fprintf('Frequency | MATLAB Gain | FPGA Gain (dB)\n');

for f = 1:NUM_FREQS

    fprintf('%8.0f | %11.4f | %14.4f\n', ...
        freq_list(f), ...
        gain_matlab_db(f), ...
        gain_fpga_db(f));

end


%% =========================================================
% 11. EXCEL EXPORT
% ==========================================================

% Ask user where to save the Excel file
save_folder = uigetdir(pwd, 'Select folder to save FIR Excel report');

if save_folder == 0
    fprintf('\nExcel export cancelled by user.\n');
else

    filename = fullfile(save_folder, 'FIR_DDS_Frequency_Sweep.xlsx');

    % Results sheet
    results_header = { ...
        'Sample Index', ...
        'Frequency (Hz)', ...
        'Input Sample', ...
        'MATLAB Float Output', ...
        'MATLAB Fixed Output', ...
        'FPGA Output', ...
        'Error', ...
        'Absolute Error'};

    results_data = [(1:TOTAL_SAMPLES)', ...
                    frequency_index, ...
                    double(samples_all), ...
                    matlab_float_output, ...
                    matlab_fixed_output, ...
                    fpga_output, ...
                    error_signal, ...
                    absolute_error];

    results_cell = [results_header; num2cell(results_data)];

    % Coefficients sheet
    coeff_header = {'Tap', 'Float Coefficient', 'Q15 Coefficient'};

    coeff_data = [(1:NUM_TAPS)', h(:), h_fixed(:)];

    coeff_cell = [coeff_header; num2cell(coeff_data)];

    % Frequency response sheet
    frequency_header = { ...
        'Frequency (Hz)', ...
        'Input Amplitude', ...
        'MATLAB Output Amplitude', ...
        'FPGA Output Amplitude', ...
        'FPGA Output Frequency (Hz)', ...
        'MATLAB Gain', ...
        'FPGA Gain', ...
        'MATLAB Gain (dB)', ...
        'FPGA Gain (dB)'};

    frequency_cell = [frequency_header; num2cell(frequency_summary)];

    % Summary sheet
    summary_cell = {
        'Parameter', 'Value';
        'Sampling Frequency (Hz)', Fs;
        'Cutoff Frequency (Hz)', Fc;
        'Number of Taps', NUM_TAPS;
        'Coefficient Format', 'Q15';
        'Start Frequency (Hz)', START_FREQ;
        'Stop Frequency (Hz)', STOP_FREQ;
        'Frequency Step (Hz)', FREQ_STEP;
        'Peak Amplitude', AMPLITUDE;
        'Samples per Frequency', SAMPLES_PER_FREQ;
        'Number of Frequencies', NUM_FREQS;
        'Total Samples', TOTAL_SAMPLES;
        'Settling Samples Ignored', SETTLING_SAMPLES;
        'Mismatch Count', mismatch_count;
        'Maximum Error', max_error;
        'Mean Absolute Error', mean_error
    };

    try

        xlswrite(filename, results_cell, 'Results');
        xlswrite(filename, coeff_cell, 'Coefficients');
        xlswrite(filename, frequency_cell, 'Frequency Response');
        xlswrite(filename, summary_cell, 'Summary');

        fprintf('\nExcel file saved successfully:\n%s\n', filename);

    catch

        warning('Excel export failed. Saving CSV files instead.');

        csvwrite(fullfile(save_folder, 'FIR_Results.csv'), results_data);
        csvwrite(fullfile(save_folder, 'FIR_Coefficients.csv'), coeff_data);
        csvwrite(fullfile(save_folder, 'FIR_Frequency_Response.csv'), frequency_summary);

        fprintf('\nCSV files saved successfully in:\n%s\n', save_folder);

    end

end
%% =========================================================
% 12. PLOT INPUT SIGNAL
% ==========================================================

figure;

plot((0:TOTAL_SAMPLES-1)/Fs, input_signal);

grid on;

xlabel('Time (seconds)');
ylabel('Amplitude');

title('DDS Input Signal - Frequency Sweep');


%% =========================================================
% 13. PLOT MATLAB AND FPGA OUTPUT
% ==========================================================

figure;

plot(1:TOTAL_SAMPLES, matlab_fixed_output, 'b');
hold on;

plot(1:TOTAL_SAMPLES, fpga_output, 'r--');

grid on;

xlabel('Sample Index');
ylabel('Amplitude');

title('MATLAB Fixed-Point Output vs FPGA Output');

legend('MATLAB Fixed-Point', 'FPGA');


%% =========================================================
% 14. PLOT OUTPUT ERROR
% ==========================================================

figure;

plot(1:TOTAL_SAMPLES, error_signal);

grid on;

xlabel('Sample Index');
ylabel('Error');

title('MATLAB Fixed-Point vs FPGA Error');


%% =========================================================
% 15. PLOT FIR FREQUENCY RESPONSE
% ==========================================================

figure;

plot(freq_list, gain_matlab_db, 'b-o');
hold on;

plot(freq_list, gain_fpga_db, 'r--s');

grid on;

xlabel('Input Frequency (Hz)');
ylabel('Gain (dB)');

title('FIR Filter Frequency Response');

legend('MATLAB Fixed-Point', 'FPGA');

xlim([START_FREQ STOP_FREQ]);


%% =========================================================
% 16. FINAL STATUS
% ==========================================================

fprintf('\n========== TEST COMPLETED ==========\n');

fprintf('Frequency sweep : %d Hz to %d Hz\n', ...
    START_FREQ, STOP_FREQ);

fprintf('Frequency step : %d Hz\n', FREQ_STEP);

fprintf('Total samples  : %d\n', TOTAL_SAMPLES);

fprintf('Mismatch count : %d\n', mismatch_count);

fprintf('Maximum error  : %f\n', max_error);

fprintf('Mean error     : %f\n', mean_error);

fprintf('Results saved in: %s\n', filename);

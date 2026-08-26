%RUN_PARALLEL_DECODER_TESTS MATLAB equivalent of tb_parallel_scl_decoder_top.v.
%
% Run from this folder or the repository root:
%   run('MATLABesque/run_parallel_decoder_tests.m')

clear;
clc;

script_dir = fileparts(mfilename('fullpath'));
addpath(script_dir);

p = polar_params();

tests = {
    uint16(hex2dec('0000')), 'TC01_all_zeros';
    uint16(hex2dec('FFFF')), 'TC02_all_ones';
    uint16(hex2dec('AAAA')), 'TC03_alt_1010';
    uint16(hex2dec('5555')), 'TC04_alt_0101';
    uint16(hex2dec('0001')), 'TC05_single_lsb';
    uint16(hex2dec('8000')), 'TC06_single_msb';
    uint16(hex2dec('00FF')), 'TC07_low_byte_ones';
    uint16(hex2dec('FF00')), 'TC08_high_byte_ones';
    uint16(hex2dec('0F0F')), 'TC09_nibble_0F0F';
    uint16(hex2dec('F0F0')), 'TC10_nibble_F0F0';
    uint16(hex2dec('1234')), 'TC11_arb_1234';
    uint16(hex2dec('DEAD')), 'TC12_arb_DEAD';
    uint16(hex2dec('BEEF')), 'TC13_arb_BEEF';
    uint16(hex2dec('55AA')), 'TC14_arb_55AA';
    uint16(hex2dec('0100')), 'TC15_walk_0100';
    uint16(hex2dec('4000')), 'TC16_walk_4000';
};

fprintf('\n========== MATLAB Parallel Core Decoder Tests (N=%d, K=%d, L=%d) ==========\n', ...
    p.N, p.K, p.LIST_SIZE);
fprintf('  Format: PASS/FAIL  <test name>  info=<input>  got=<output>  [expected=<ref>]\n');
fprintf('==========================================================================\n\n');

pass_count = 0;
fail_count = 0;

for t = 1:size(tests, 1)
    info = tests{t, 1};
    tc_name = tests{t, 2};

    [v_word, x_word] = polar_encode_codeword(info, p);
    llr = zeros(1, p.N);
    llr(~x_word) = p.LLR_POS;
    llr(x_word) = p.LLR_NEG;

    expected_bits = compute_expected(v_word, p);
    got_bits = parallel_core_decoder(llr, p);
    expected = bits_to_u16(expected_bits);
    got = bits_to_u16(got_bits);

    if got == expected
        fprintf('  PASS  %-20s  info=0x%04X  got=0x%04X\n', tc_name, info, got);
        pass_count = pass_count + 1;
    else
        fprintf('  FAIL  %-20s  info=0x%04X  got=0x%04X  expected=0x%04X\n', ...
            tc_name, info, got, expected);
        fail_count = fail_count + 1;
    end
end

fprintf('\n==========================================================================\n');
fprintf('  RESULTS: %d / %d tests passed\n', pass_count, pass_count + fail_count);
fprintf('==========================================================================\n\n');

if fail_count == 0
    fprintf('  ALL TESTS PASSED\n\n');
else
    error('%d deterministic test(s) failed.', fail_count);
end

fprintf('\n==================== Noisy LLR BER Smoke Test ====================\n');
fprintf('  BPSK AWGN LLRs, deterministic random seed = 0x5EED5120\n');
fprintf('  Note: low Eb/N0 is expected to produce bit/frame errors.\n');

rng(hex2dec('5EED5120'), 'twister');
run_noisy_snr(0.0, 3, 'SNR_0p0dB', p);
run_noisy_snr(2.0, 3, 'SNR_2p0dB', p);
run_noisy_snr(4.0, 3, 'SNR_4p0dB', p);
fprintf('\n===================================================================\n');

function run_noisy_snr(ebn0_db, frames, snr_name, p)
    bit_errors = 0;
    frame_errors = 0;
    total_bits = frames * p.K;
    rate = p.K / p.N;
    ebn0_linear = 10 ^ (ebn0_db / 10);
    sigma = sqrt(1 / (2 * rate * ebn0_linear));

    fprintf('\n--- Noisy AWGN sweep: %s  Eb/N0=%0.2f dB  frames=%d  sigma=%0.4f ---\n', ...
        snr_name, ebn0_db, frames, sigma);

    for frame_idx = 0:(frames - 1)
        info = uint16(0);
        for j = 0:(p.K - 1)
            if randi([0 1]) == 1
                info = bitor(info, bitshift(uint16(1), j));
            end
        end

        [v_word, x_word] = polar_encode_codeword(info, p);
        expected_bits = compute_expected(v_word, p);

        llr = zeros(1, p.N);
        for j = 1:p.N
            tx_symbol = 1.0;
            if x_word(j)
                tx_symbol = -1.0;
            end
            rx_symbol = tx_symbol + sigma * randn();
            llr_real = (2.0 * rx_symbol / (sigma * sigma)) * bitshift(1, p.LLR_FRAC);
            llr(j) = quantize_llr(llr_real, p);
        end

        got_bits = parallel_core_decoder(llr, p);
        frame_bit_errors = sum(got_bits ~= expected_bits);
        bit_errors = bit_errors + frame_bit_errors;
        if frame_bit_errors ~= 0
            frame_errors = frame_errors + 1;
        end
        fprintf('  NOISY frame=%d  bit_errors=%d / %d\n', frame_idx, frame_bit_errors, p.K);
    end

    ber = bit_errors / total_bits;
    fprintf('  BER_SUMMARY  %s  Eb/N0=%0.2f dB  frames=%d  bit_errors=%d/%d  BER=%0.6e  FER=%d/%d\n', ...
        snr_name, ebn0_db, frames, bit_errors, total_bits, ber, frame_errors, frames);
end

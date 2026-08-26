function info_bits = parallel_core_decoder(llr, p)
%PARALLEL_CORE_DECODER Observable equivalent of parallel_scl_decoder_top.
%
% The Verilog top's default parameter USE_HARD_RECONSTRUCTION_OUTPUT is 1.
% Therefore final info_bits are produced by hard decisions on the full LLR
% block, the same five-stage polar butterfly, and the top-level bit-reversal
% extraction loop in TS_DONE.

if numel(llr) ~= p.N
    error('parallel_core_decoder:BadLength', 'Expected %d LLR values.', p.N);
end

hard_v = llr(:).' < 0;

stage = 0;
while bitshift(1, stage) < p.N
    stride = bitshift(1, stage);
    for ii = 0:(2 * stride):(p.N - 1)
        for jj = 0:(stride - 1)
            a = ii + jj + 1;
            b = ii + jj + stride + 1;
            hard_v(a) = xor(hard_v(a), hard_v(b));
        end
    end
    stage = stage + 1;
end

info_bits = false(1, p.K);
for hdi = 0:(p.K - 1)
    hd_br = bit_rev(hdi, p.LOG2_N);
    hd_blk = floor(double(hd_br) / p.N_SUB);
    hd_pos = bit_rev(mod(hd_br, p.N_SUB), p.LOG2_NSUB);
    hd_idx = hd_pos + hd_blk * p.N_SUB;
    info_bits(hdi + 1) = hard_v(hd_idx + 1);
end
end

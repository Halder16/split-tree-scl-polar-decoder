function [v_word, x_word] = polar_encode_codeword(info_word, p)
%POLAR_ENCODE_CODEWORD Mirrors tb_parallel_scl_decoder_top.encode_codeword.
% v_word and x_word are 1xN logical vectors with zero-based index i at i+1.

info_bits = u16_to_bits(info_word);
v_word = false(1, p.N);

for j = 0:(p.K - 1)
    v_word(p.FREE_V(j + 1) + 1) = info_bits(j + 1);
end

x_word = v_word;
stage = 0;
while bitshift(1, stage) < p.N
    stride = bitshift(1, stage);
    for ii = 0:(2 * stride):(p.N - 1)
        for jj = 0:(stride - 1)
            a = ii + jj + 1;
            b = ii + jj + stride + 1;
            x_word(a) = xor(x_word(a), x_word(b));
        end
    end
    stage = stage + 1;
end
end

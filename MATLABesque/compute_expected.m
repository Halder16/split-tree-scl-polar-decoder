function expected = compute_expected(v_word, p)
%COMPUTE_EXPECTED Mirrors tb_parallel_scl_decoder_top.compute_expected.

u_hat = false(1, p.N);
for i = 0:(p.N - 1)
    br = bit_rev(i, p.LOG2_N);
    blk = floor(double(br) / p.N_SUB);
    pos = bit_rev(mod(br, p.N_SUB), p.LOG2_NSUB);
    idx = pos + blk * p.N_SUB;
    u_hat(i + 1) = v_word(idx + 1);
end

expected = u_hat(1:p.K);
end

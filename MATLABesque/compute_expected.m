function expected = compute_expected(v_word, p)
%COMPUTE_EXPECTED Information bits contained in the encoder input v_word.

expected = v_word(p.FREE_V + 1);
end

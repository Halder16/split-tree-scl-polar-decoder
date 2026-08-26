function q = quantize_llr(llr_real, p)
%QUANTIZE_LLR Saturating integer quantizer matching the Verilog testbench.

llr_int = fix(llr_real);
if llr_int > p.LLR_MAX
    q = p.LLR_MAX;
elseif llr_int < p.LLR_MIN
    q = p.LLR_MIN;
else
    q = llr_int;
end
end

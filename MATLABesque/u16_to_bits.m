function bits = u16_to_bits(word)
%U16_TO_BITS Return a 1x16 LSB-first bit vector, matching Verilog [K-1:0].

bits = false(1, 16);
for k = 0:15
    bits(k + 1) = bitand(bitshift(uint16(word), -k), 1) ~= 0;
end
end

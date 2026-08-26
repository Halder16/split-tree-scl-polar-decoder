function word = bits_to_u16(bits)
%BITS_TO_U16 Pack an LSB-first bit vector into a uint16.

word = uint16(0);
for k = 0:(numel(bits) - 1)
    if bits(k + 1)
        word = bitor(word, bitshift(uint16(1), k));
    end
end
end

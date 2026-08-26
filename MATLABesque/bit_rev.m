function r = bit_rev(x, width)
%BIT_REV Reverse the low WIDTH bits of zero-based integer X.

r = 0;
for k = 0:(width - 1)
    r = bitor(bitshift(r, 1), bitand(bitshift(x, -k), 1));
end
end

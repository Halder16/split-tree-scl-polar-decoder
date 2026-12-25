function p = polar_params()
%POLAR_PARAMS Constants matching stuff_idk/polar_params.vh.

p.N = 32;
p.LOG2_N = 5;
p.K = 16;
p.M = 4;
p.N_SUB = 8;
p.LOG2_NSUB = 3;
p.LIST_SIZE = 2;
p.LLR_FRAC = 10;
p.LLR_POS = hex2dec('1000');   % +4.0 in Q5.10
p.LLR_NEG = -hex2dec('1000');  % -4.0 in Q5.10
p.LLR_MAX = 32767;
p.LLR_MIN = -32767;

% FROZEN_U: bit i = 1 -> u(i) frozen, same value as `FROZEN_U in the Verilog.
p.FROZEN_U = uint32(hex2dec('001717FF'));
p.FREE_U = find(~bitget(p.FROZEN_U, 1:p.N)) - 1;
% FREE_V(j): position of info bit j in the encoder input u*B_N.
p.FREE_V = arrayfun(@(i) bit_rev(i, p.LOG2_N), p.FREE_U);
end

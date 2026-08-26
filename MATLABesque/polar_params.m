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
p.LLR_MIN = -32768;

p.FROZEN_V = uint32(hex2dec('EEE8E888'));
p.FREE_V = [0 1 2 4 5 6 8 9 10 12 16 17 18 20 24 28];
end

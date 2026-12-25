function info_bits = parallel_core_decoder(llr, p)
%PARALLEL_CORE_DECODER Split-4 parallel SCL decoder (Li/Shen/Tse, Sec. II.F).
% MATLAB port of parallel_scl() in sim/model.py. llr holds Q5.10 integers.

if numel(llr) ~= p.N
    error('parallel_core_decoder:BadLength', 'Expected %d LLR values.', p.N);
end

rev = arrayfun(@(i) bit_rev(i, p.LOG2_NSUB), 0:(p.N_SUB - 1)) + 1;
win = cell(1, 4);
for q = 1:4
    block = llr((q - 1) * p.N_SUB + (1:p.N_SUB));
    win{q} = block(rev);
end
order = [0 2 1 3];              % v(k + q*N/4) = u(4k + order(q))

metric = 0;                     % one entry per path
paths = {false(4, 0)};          % rows a,b,c,d; one column per decided step

for k = 0:(p.N_SUB - 1)
    cand_metric = [];
    cand_path = {};
    for l = 1:numel(paths)
        leaf = zeros(1, 4);
        for q = 1:4
            leaf(q) = leaf_llr(win{q}, paths{l}(q, :), k, p);
        end
        for combo = 0:15
            v = bitget(combo, 1:4) == 1;
            if any(v & bitget(p.FROZEN_U, 4 * k + order + 1))
                continue;
            end
            bits = split4(v);
            sgn = 2 * bits - 1;                 % bit 1 -> +llr, bit 0 -> -llr
            cand_metric(end + 1) = metric(l) + sum(softplus(sgn .* leaf)); %#ok<AGROW>
            cand_path{end + 1} = [paths{l}, bits.']; %#ok<AGROW>
        end
    end
    [~, idx] = sort(cand_metric);               % stable, like the RTL sorter
    idx = idx(1:min(p.LIST_SIZE, numel(idx)));
    metric = cand_metric(idx);
    paths = cand_path(idx);
end

u = false(1, p.N);
for k = 0:(p.N_SUB - 1)
    u(4 * k + order + 1) = split4(paths{1}(:, k + 1).');   % self-inverse
end
info_bits = u(p.FREE_U + 1);
end

function out = split4(v)
% Paper Eq. (11): (v_k, v_k+N/4, v_k+N/2, v_k+3N/4) -> (a, b, c, d)
out = [mod(sum(v), 2), xor(v(2), v(4)), xor(v(3), v(4)), v(4)] == 1;
end

function y = leaf_llr(y, bits, k, p)
% LLR of bit k of a block, given the bits decided so far.
while numel(y) > 1
    h = numel(y) / 2;
    a = y(1:h);
    b = y(h + 1:end);
    if k < h
        s = ones(1, h);
        s((a < 0) ~= (b < 0)) = -1;
        y = s .* min(abs(a), abs(b));
    else
        c = encode(bits(1:h));
        y = max(-p.LLR_MAX, min(p.LLR_MAX, (1 - 2 * c) .* a + b));
        bits = bits(h + 1:end);
        k = k - h;
    end
end
end

function x = encode(v)
if numel(v) == 1
    x = v;
else
    h = numel(v) / 2;
    b = encode(v(h + 1:end));
    x = [xor(encode(v(1:h)), b), b];
end
end

function y = softplus(x)
% Tao JSSC'21 Eq. (8) in Q5.10
y = floor((x + 1024) / 2);
y(x <= -1024) = 0;
y(x >= 1024) = x(x >= 1024);
end

#!/usr/bin/env python3
"""Reference model for the split-4 parallel SCL decoder (Li/Shen/Tse, Sec. II.F).

Written from the paper's equations, not from the RTL: every leaf LLR is
recomputed recursively from the received block and the bits decided so far, so
it cannot share a memory-addressing or path-copy bug with the Verilog.
The arithmetic (Q5.10, min-sum f, saturating g, piecewise softplus) does match
the RTL, so outputs can be compared bit for bit.

  model.py mask                         print the frozen masks
  model.py vectors N K EBN0 FRAMES SEED OUT   write a vector file for tb_vectors.v
  model.py fer N K FRAMES               compare decoders over Eb/N0
"""
import math, random, sys
from concurrent.futures import ProcessPoolExecutor

ONE, MAX, L = 1024, 32767, 2

def frozen_mask(n, k):
    """BEC(0.5) construction; index = decode order. Bit i set = frozen."""
    def z(i):
        p = 0.5
        for b in reversed(range(n.bit_length() - 1)):
            p = p * p if i >> b & 1 else 2 * p - p * p
        return p
    best = sorted(range(n), key=lambda i: (z(i), -i))[:k]
    return ((1 << n) - 1) ^ sum(1 << i for i in best)

def encode(v):
    if len(v) == 1:
        return v
    h = len(v) // 2
    a, b = encode(v[:h]), encode(v[h:])
    return [x ^ y for x, y in zip(a, b)] + b

def bitrev(x):
    n = len(x).bit_length() - 1
    return [x[int(format(i, f'0{n}b')[::-1], 2)] for i in range(len(x))]

def sat(x):
    return max(-MAX, min(MAX, x))

def leaf(y, bits, k):
    """LLR of bit k of a block, given decided bits[0:k]. y is bit-reversed."""
    if len(y) == 1:
        return y[0]
    h = len(y) // 2
    if k < h:
        f = [min(abs(a), abs(b)) * (1 if (a < 0) == (b < 0) else -1)
             for a, b in zip(y, y[h:])]
        return leaf(f, bits, k)
    c = encode(bits[:h])
    return leaf([sat(b - a if u else b + a) for a, b, u in zip(y, y[h:], c)],
                bits[h:], k - h)

def softplus(x):
    return 0 if x <= -ONE else x if x >= ONE else (x + ONE) >> 1

def parallel_scl(llr, mask, m=4):
    """m component decoders + joint path selection. m=1 is conventional SCL."""
    s = len(llr) // m
    win = [bitrev(llr[i * s:(i + 1) * s]) for i in range(m)]
    order = bitrev(list(range(m)))          # v_k+qN/m is u[m*k + order[q]]
    paths = [(0, [[] for _ in range(m)])]
    for k in range(s):
        combos = [v for v in range(1 << m)
                  if not any(v >> q & 1 and mask >> (m * k + order[q]) & 1 for q in range(m))]
        cand = []
        for pm, sub in paths:
            lf = [leaf(win[q], sub[q], k) for q in range(m)]
            for v in combos:
                # Eq. (11): component bits (a,b,c,d) from (v_k, v_k+N/4, ...)
                bits = encode([v >> q & 1 for q in range(m)])
                inc = sum(softplus(x if b else -x) for x, b in zip(lf, bits))
                cand.append((pm + inc, sub, bits))
        cand.sort(key=lambda c: c[0])            # stable, like the RTL sorter
        paths = [(pm, [h + [b] for h, b in zip(sub, bits)]) for pm, sub, bits in cand[:L]]
    sub = paths[0][1]
    u = [0] * len(llr)
    for k in range(s):
        for q, b in enumerate(encode([sub[q][k] for q in range(m)])):  # F is its own inverse
            u[m * k + order[q]] = b
    return u

def info_of(u, mask):
    return sum(u[i] << j for j, i in enumerate(i for i in range(len(u)) if not mask >> i & 1))

def frame(rng, n, k, mask, ebn0):
    info = rng.getrandbits(k)
    u = [0] * n
    for j, i in enumerate(i for i in range(n) if not mask >> i & 1):
        u[i] = info >> j & 1
    x = encode(bitrev(u))
    if ebn0 is None:
        return info, [-4096 if b else 4096 for b in x]
    var = 1 / (2 * (k / n) * 10 ** (ebn0 / 10))
    return info, [max(-32768, min(MAX, int(2 * (1 - 2 * b + rng.gauss(0, math.sqrt(var))) / var * ONE)))
                  for b in x]

def vectors(n, k, ebn0, frames, seed, out):
    rng, mask, bad = random.Random(seed), frozen_mask(n, k), 0
    with open(out, 'w') as fh:
        for _ in range(frames):
            info, llr = frame(rng, n, k, mask, ebn0)
            got = info_of(parallel_scl(llr, mask), mask)
            bad += got != info
            fh.write(f'{info:x} {got:x} ' + ' '.join(f'{x & 0xffff:x}' for x in llr) + '\n')
    print(f'{out}: {frames} frames, model frame errors {bad}')

def fer_job(a):
    ebn0, frames, seed, n, k = a
    rng = random.Random(seed)
    mask = frozen_mask(n, k)
    e = [0, 0, 0]
    for _ in range(frames):
        info, llr = frame(rng, n, k, mask, ebn0)
        e[0] += info_of(bitrev(encode([int(x < 0) for x in llr])), mask) != info   # old workaround
        e[1] += info_of(parallel_scl(llr, mask, 1), mask) != info
        e[2] += info_of(parallel_scl(llr, mask, 4), mask) != info
    return e

if __name__ == '__main__':
    cmd = sys.argv[1] if len(sys.argv) > 1 else ''
    if cmd == 'mask':
        for n, k in ((32, 16), (128, 64)):
            print(n, k, f"{n}'h{frozen_mask(n, k):0{n // 4}x}")
    elif cmd == 'vectors':
        n, k, e, fr, seed, out = sys.argv[2:]
        vectors(int(n), int(k), None if e == 'clean' else float(e), int(fr), int(seed), out)
    elif cmd == 'fer':
        n, k, total, J = *map(int, sys.argv[2:5]), 6
        print('Eb/N0   hard-slice   serial SCL   parallel SCL   (frame error rate)')
        with ProcessPoolExecutor(J) as ex:
            for e in (0, 1, 2, 3, 4, 5):
                r = list(ex.map(fer_job, [(e, total // J, 100 * e + j, n, k) for j in range(J)]))
                cnt = total // J * J
                print(f'{e:4d}   ' + '   '.join(f'{sum(c) / cnt:10.4f}' for c in zip(*r)))
    else:
        sys.exit(__doc__)

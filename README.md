# Split-Tree SCL Polar Decoder

Verilog implementation of the four-component parallel SC-List decoder from
*Parallel Decoders of Polar Codes* (Li, Shen, Tse), with path-metric and
reconciliation ideas from Tao et al., JSSC 2021. It is an academic prototype.

| | Default | `-DPOLAR_N128` |
|---|---|---|
| N / K | 32 / 16 | 128 / 64 |
| Component decoders | 4 x N=8 | 4 x N=32 |
| List size | 2 | 2 |

## Conventions

- `x = u * B_N * F^(kron n)`. A positive LLR means bit 0. LLRs are signed Q5.10.
- `FROZEN_U` in `stuff_idk/polar_params.vh`: bit i = 1 means `u[i]` is frozen.
- `info_bits[j]` is the j-th non-frozen `u` bit, lowest index first.

## Tests

```bash
sim/run_tests.sh
```

This needs `iverilog` and `python3`. It runs every testbench and compares the RTL
bit for bit with `sim/model.py`, a separate model written from the paper's
equations, on noiseless and noisy frames for N=32 and N=128. Add `+vcd` to a
`vvp` command to get a waveform dump.

## Frame error rate, N=32, K=16, L=2

From `python3 sim/model.py fer 32 16 6000`. "Hard slice" makes a hard decision on
each LLR and inverts the encoder, with no error correction.

| Eb/N0 (dB) | Hard slice | Serial SCL | Parallel SCL |
|---|---|---|---|
| 0 | 0.9342 | 0.3602 | 0.3592 |
| 1 | 0.8947 | 0.2048 | 0.2043 |
| 2 | 0.8283 | 0.0923 | 0.0918 |
| 3 | 0.7275 | 0.0313 | 0.0315 |
| 4 | 0.6050 | 0.0073 | 0.0073 |
| 5 | 0.4595 | 0.0015 | 0.0015 |

As the paper reports, splitting the decoder does not cost error-rate performance.

## Limits

- The sorter in `parallel_combiner.v` is written for a list size of 2.
- There is no CRC-aided path selection.
- The 2/4/8-frame tops replicate the whole decoder. They do not share hardware
  between frames as Tao's design does.

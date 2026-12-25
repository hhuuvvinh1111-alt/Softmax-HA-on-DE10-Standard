"""
gen_test_vectors.py
====================
Tao cac vector dau vao tuong tu tb_softmax_top.sv.

9 pattern:
    P_NEG          : ngau nhien signed trong [-SAFE_LIM, -1]
    P_POS          : ngau nhien signed trong [+1, +SAFE_LIM]
    P_MIX          : ngau nhien signed trong [-SAFE_LIM, +SAFE_LIM]
    B_ALL_MAX      : tat ca = 0x7FFF  (+7.9998 Q4.12)
    B_ALL_MIN      : tat ca = 0x8000  (-8.0    Q4.12)
    B_ZERO         : tat ca = 0
    B_EXTREME_MIX  : ngau nhien giua 0x7FFF va 0x8000
    B_EDGE_SAFE    : ngau nhien trong {+SAFE_LIM, -SAFE_LIM, 0, +1, -1}
    B_FIRST_LAST   : phan tu dau & cuoi = +SAFE_LIM, con lai = -SAFE_LIM

4 kich thuoc N: 4096, 8192, 16384, 32768

Cach dung:
    python gen_test_vectors.py                       # chay tat ca, xuat .hex
    python gen_test_vectors.py --pattern MIX --n 4096 # 1 test cu the
    python gen_test_vectors.py --seed 42             # doi seed

Output:
    - In thong ke ra console
    - Xuat file hex/bin vao thu muc ./test_vectors/
      Moi file: 1 dong = 1 gia tri hex 4 ky tu (unsigned 16-bit)
"""

import argparse
import math
import os
import random
from typing import List, Optional, Tuple

# ==================================================================
# Tham so (giong het tb_softmax_top.sv)
# ==================================================================
K_DIM    = 32
DATA_W   = 16
FRAC_W   = 12
FRAC_O_W = 15
N_MAX    = 32768
N_W      = int(math.ceil(math.log2(N_MAX + 1)))
SAFE_LIM = 22528   # 5.5 * 2^12 : chua tran o pre_process

SIZES = [4096, 8192, 16384, 32768]

# ==================================================================
# Tien ich bit
# ==================================================================
def mask(w: int) -> int:
    return (1 << w) - 1

def to_signed(val: int, w: int) -> int:
    val &= mask(w)
    if val >= (1 << (w - 1)):
        val -= (1 << w)
    return val

def to_unsigned(val: int, w: int) -> int:
    return val & mask(w)


# ==================================================================
# Enum pattern (giong pat_e trong SV)
# ==================================================================
PATTERNS = [
    "P_NEG",
    "P_POS",
    "P_MIX",
    "B_ALL_MAX",
    "B_ALL_MIN",
    "B_ZERO",
    "B_EXTREME_MIX",
    "B_EDGE_SAFE",
    "B_FIRST_LAST",
]

# Pattern nao dung wrap reference (full-range, co the tran pre_process)
WRAP_REF_PATTERNS = {"B_ALL_MAX", "B_ALL_MIN", "B_EXTREME_MIX"}


# ==================================================================
# Tao vector  (giong task gen_vector trong SV)
# ==================================================================
def gen_vector(pattern: str, n: int, rng: random.Random) -> List[int]:
    """
    Tao list n gia tri signed DATA_W-bit (tra ve dang unsigned 16-bit).

    Tuong ung task gen_vector trong tb_softmax_top.sv:
        P_NEG         : rnd_range(-SAFE_LIM, -1)
        P_POS         : rnd_range(1, SAFE_LIM)
        P_MIX         : rnd_range(-SAFE_LIM, SAFE_LIM)
        B_ALL_MAX     : 0x7FFF
        B_ALL_MIN     : 0x8000
        B_ZERO        : 0x0000
        B_EXTREME_MIX : random 0x7FFF hoac 0x8000
        B_EDGE_SAFE   : random tu {+SAFE_LIM, -SAFE_LIM, 0, +1, -1}
        B_FIRST_LAST  : dau & cuoi = +SAFE_LIM, con lai = -SAFE_LIM
    """
    vec = []
    for i in range(n):
        if pattern == "P_NEG":
            val = rng.randint(-SAFE_LIM, -1)
        elif pattern == "P_POS":
            val = rng.randint(1, SAFE_LIM)
        elif pattern == "P_MIX":
            val = rng.randint(-SAFE_LIM, SAFE_LIM)
        elif pattern == "B_ALL_MAX":
            val = 0x7FFF   # = to_signed(0x7FFF, 16) = +32767
        elif pattern == "B_ALL_MIN":
            val = to_signed(0x8000, 16)   # = -32768
        elif pattern == "B_ZERO":
            val = 0
        elif pattern == "B_EXTREME_MIX":
            val = to_signed(0x7FFF, 16) if rng.randint(0, 1) else to_signed(0x8000, 16)
        elif pattern == "B_EDGE_SAFE":
            choice = rng.randint(0, 4)
            if choice == 0:
                val = SAFE_LIM
            elif choice == 1:
                val = -SAFE_LIM
            elif choice == 2:
                val = 0
            elif choice == 3:
                val = 1
            else:
                val = -1
        elif pattern == "B_FIRST_LAST":
            if i == 0 or i == n - 1:
                val = SAFE_LIM
            else:
                val = -SAFE_LIM
        else:
            val = 0

        vec.append(to_unsigned(val, DATA_W))
    return vec


# ==================================================================
# Tinh golden reference  (giong task compute_ref trong SV)
# ==================================================================
def pre_wrap(x_signed: int) -> int:
    """
    Mo phong phep nhan log2(e) cua pre_process, cat 16 bit (wrap).

    SV:
        m = x + (x >>> 2) + (x >>> 3) + (x >>> 4) + (x >>> 8) + (x >>> 12);
        t = m[15:0];   // cat 16 bit thap -> co the wrap
    
    Luu y: SV >>> tren int (32-bit signed) = arithmetic shift right.
    """
    x = x_signed   # Python int da la signed
    m = x + (x >> 2) + (x >> 3) + (x >> 4) + (x >> 8) + (x >> 12)
    # Cat 16 bit thap va chuyen ve signed
    return to_signed(m & 0xFFFF, 16)


def compute_ref(vec: List[int], n: int) -> Tuple[List[float], List[float]]:
    """
    Tinh 2 golden reference:
        p_ideal[i] = exp(x_i) / sum(exp(x_j))           -- softmax ly tuong
        p_wrap[i]  = 2^(xw_i) / sum(2^(xw_j))           -- softmax voi pre_process wrap

    voi:
        x_i  = vec[i] (signed Q4.12) / 2^12
        xw_i = pre_wrap(vec[i]) / 2^12

    Tuong ung task compute_ref trong tb_softmax_top.sv.
    """
    import math as _math

    # Tinh x thuc va xw thuc
    x_real = []
    xw_real = []
    for i in range(n):
        xi = to_signed(vec[i], DATA_W) / 4096.0
        xwi = pre_wrap(to_signed(vec[i], DATA_W)) / 4096.0
        x_real.append(xi)
        xw_real.append(xwi)

    # Tim max de tranh overflow khi exp
    xmax_i = max(x_real)
    xmax_w = max(xw_real)

    # Tinh exp(x - xmax) va 2^(xw - xmax_w)
    exp_ideal = [_math.exp(x - xmax_i) for x in x_real]
    exp_wrap  = [2.0 ** (xw - xmax_w) for xw in xw_real]

    sum_i = sum(exp_ideal)
    sum_w = sum(exp_wrap)

    p_ideal = [e / sum_i for e in exp_ideal]
    p_wrap  = [e / sum_w for e in exp_wrap]

    return p_ideal, p_wrap


# ==================================================================
# Xuat file
# ==================================================================
def write_hex_file(filepath: str, vec: List[int]):
    """Xuat 1 dong = 1 gia tri hex 4 ky tu (unsigned 16-bit)."""
    with open(filepath, 'w') as f:
        for v in vec:
            f.write(f"{v & 0xFFFF:04X}\n")


def write_bin_file(filepath: str, vec: List[int]):
    """Xuat 1 dong = 16 bit binary."""
    with open(filepath, 'w') as f:
        for v in vec:
            f.write(f"{v & 0xFFFF:016b}\n")


def write_memh_file(filepath: str, vec: List[int]):
    """
    Xuat dinh dang $readmemh (Verilog/SV):
        // @0000
        XXXX
        XXXX
        ...
    Co the dung $readmemh("file.memh", mem) trong SV.
    """
    with open(filepath, 'w') as f:
        f.write(f"// Generated test vector - {len(vec)} elements\n")
        f.write(f"// @0000\n")
        for v in vec:
            f.write(f"{v & 0xFFFF:04X}\n")


def write_block_memh_file(filepath: str, vec: List[int]):
    """
    Xuat dinh dang $readmemh cho packed array [K_DIM-1:0][DATA_W-1:0].
    Moi dong = 1 block = K_DIM * DATA_W bit = K_DIM * 4 hex chars.
    
    Thu tu: data[K_DIM-1] o MSB, data[0] o LSB (giong packed array SV).
    """
    nblk = len(vec) // K_DIM
    with open(filepath, 'w') as f:
        f.write(f"// Generated test vector - {nblk} blocks x {K_DIM} elements\n")
        for b in range(nblk):
            block = vec[b * K_DIM : (b + 1) * K_DIM]
            # Packed: data[K_DIM-1] la MSB
            packed = 0
            for j in range(K_DIM - 1, -1, -1):
                packed = (packed << DATA_W) | (block[j] & mask(DATA_W))
            hex_str = f"{packed:0{K_DIM * DATA_W // 4}X}"
            f.write(f"{hex_str}\n")


# ==================================================================
# Thong ke vector
# ==================================================================
def print_stats(vec: List[int], pattern: str, n: int):
    """In thong ke co ban cua vector."""
    signed_vals = [to_signed(v, DATA_W) for v in vec]
    float_vals  = [s / 4096.0 for s in signed_vals]

    print(f"  Range signed : [{min(signed_vals):+6d}, {max(signed_vals):+6d}]")
    print(f"  Range float  : [{min(float_vals):+8.4f}, {max(float_vals):+8.4f}]")
    print(f"  Unique values: {len(set(signed_vals))}")

    # Phan phoi don gian
    neg = sum(1 for s in signed_vals if s < 0)
    zero = sum(1 for s in signed_vals if s == 0)
    pos = sum(1 for s in signed_vals if s > 0)
    print(f"  Distribution : neg={neg} zero={zero} pos={pos}")

    # Mau dau (5 phan tu dau va cuoi)
    print(f"  First 5 (hex): {' '.join(f'0x{vec[i]:04X}' for i in range(min(5, n)))}")
    if n > 5:
        print(f"  Last  5 (hex): {' '.join(f'0x{vec[n-5+i]:04X}' for i in range(5))}")


# ==================================================================
# Main
# ==================================================================
def main():
    parser = argparse.ArgumentParser(
        description="Tao vector dau vao cho softmax_top testbench")
    parser.add_argument("--seed", type=int, default=1,
                        help="Seed cho random (mac dinh: 1, giong SV)")
    parser.add_argument("--pattern", type=str, default=None,
                        choices=PATTERNS,
                        help="Chi chay 1 pattern (mac dinh: tat ca)")
    parser.add_argument("--n", type=int, default=None,
                        choices=SIZES,
                        help="Chi chay 1 kich thuoc N (mac dinh: tat ca)")
    parser.add_argument("--outdir", type=str, default="test_vectors",
                        help="Thu muc xuat file (mac dinh: ./test_vectors/)")
    parser.add_argument("--format", type=str, default="hex",
                        choices=["hex", "bin", "memh", "block_memh", "all"],
                        help="Dinh dang output (mac dinh: hex)")
    parser.add_argument("--no-ref", action="store_true",
                        help="Khong tinh golden reference")
    parser.add_argument("--no-file", action="store_true",
                        help="Khong xuat file, chi in ra console")
    parser.add_argument("--verbose", "-v", action="store_true",
                        help="In chi tiet tung phan tu")

    args = parser.parse_args()

    # Chon pattern va size
    patterns = [args.pattern] if args.pattern else PATTERNS
    sizes    = [args.n] if args.n else SIZES

    # Tao thu muc output
    if not args.no_file:
        os.makedirs(args.outdir, exist_ok=True)

    rng = random.Random(args.seed)

    total = 0
    print("=" * 72)
    print(f"  Test Vector Generator cho softmax_top")
    print(f"  SEED={args.seed}  K_DIM={K_DIM}  DATA_W={DATA_W}  FRAC_W={FRAC_W}")
    print(f"  SAFE_LIM={SAFE_LIM} ({SAFE_LIM/4096:.1f} Q4.12)")
    print("=" * 72)

    for n in sizes:
        nblk = n // K_DIM
        for pat in patterns:
            total += 1
            use_wrap = pat in WRAP_REF_PATTERNS

            print(f"\n--- Test #{total}: N={n}  pattern={pat}  "
                  f"ref={'wrap' if use_wrap else 'ideal'} ---")

            # Tao vector
            vec = gen_vector(pat, n, rng)
            print_stats(vec, pat, n)

            # Tinh reference
            if not args.no_ref:
                p_ideal, p_wrap = compute_ref(vec, n)
                p_ref = p_wrap if use_wrap else p_ideal

                # Thong ke reference
                ref_min = min(p_ref)
                ref_max = max(p_ref)
                ref_sum = sum(p_ref)
                print(f"  Ref range    : [{ref_min:.8f}, {ref_max:.8f}]")
                print(f"  Ref sum      : {ref_sum:.10f}")

                # In chi tiet
                if args.verbose and n <= 1024:
                    print(f"  {'idx':>5} | {'x(hex)':>6} | {'x(signed)':>9} | "
                          f"{'x(float)':>10} | {'p_ideal':>10} | {'p_wrap':>10}")
                    print(f"  {'-'*5}-+-{'-'*6}-+-{'-'*9}-+-"
                          f"{'-'*10}-+-{'-'*10}-+-{'-'*10}")
                    for i in range(n):
                        xs = to_signed(vec[i], DATA_W)
                        xf = xs / 4096.0
                        print(f"  {i:5d} | 0x{vec[i]:04X} | {xs:+9d} | "
                              f"{xf:+10.4f} | {p_ideal[i]:10.8f} | {p_wrap[i]:10.8f}")

            # Xuat file
            if not args.no_file:
                base = f"vec_N{n}_{pat}"

                if args.format in ("hex", "all"):
                    path = os.path.join(args.outdir, f"{base}.hex")
                    write_hex_file(path, vec)
                    print(f"  -> {path}")

                if args.format in ("bin", "all"):
                    path = os.path.join(args.outdir, f"{base}.bin")
                    write_bin_file(path, vec)
                    print(f"  -> {path}")

                if args.format in ("memh", "all"):
                    path = os.path.join(args.outdir, f"{base}.memh")
                    write_memh_file(path, vec)
                    print(f"  -> {path}")

                if args.format in ("block_memh", "all"):
                    path = os.path.join(args.outdir, f"{base}_block.memh")
                    write_block_memh_file(path, vec)
                    print(f"  -> {path}")

                # Xuat reference (Q1.15 hex) neu co
                if not args.no_ref:
                    ref_path = os.path.join(args.outdir, f"{base}_ref.hex")
                    with open(ref_path, 'w') as f:
                        f.write(f"// Golden reference ({'wrap' if use_wrap else 'ideal'}) "
                                f"- Q1.15 unsigned\n")
                        for p in p_ref:
                            q15 = int(round(p * 32768.0))
                            q15 = max(0, min(0xFFFF, q15))
                            f.write(f"{q15:04X}\n")
                    print(f"  -> {ref_path} (golden ref)")

        print(f"\n{'─' * 60}")

    print(f"\n{'=' * 72}")
    print(f"  Hoan tat: {total} test vector(s) da tao.")
    if not args.no_file:
        print(f"  Thu muc output: {os.path.abspath(args.outdir)}")
    print(f"{'=' * 72}")


if __name__ == "__main__":
    main()

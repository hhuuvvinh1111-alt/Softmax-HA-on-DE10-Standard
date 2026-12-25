"""
verify_softmax_results.py
==========================
Golden Model kiem tra sai so giua ket qua phan cung (output Q1.15)
va softmax toan hoc ly tuong (Float64 Standard Softmax).

Thu muc mac dinh:
  - Input vectors : D:\\pyprojects\\test_vectors
  - HW results    : D:\\pyprojects\\test_results

Dinh dang:
  - Vector dau vao: signed Q4.12 (16-bit hex)  ->  x = hex_to_signed / 4096.0
  - Ket qua HW    : unsigned Q1.15 (16-bit hex) -> y_hw = hex_val / 32768.0

Cac phep so sanh:
  1. Ideal Softmax (Chuan ly tuong toan hoc):
       y_ideal[i] = exp(x[i] - max(x)) / sum(exp(x - max(x)))
  2. Wrap Softmax (Hardware pre-process wrap model):
       Dung cho cac vector full-range (B_ALL_MAX, B_ALL_MIN, B_EXTREME_MIX)
       khi phep nhan log2(e) o pre_process bi tran bit nhu RTL.

Cach chay:
  python verify_softmax_results.py                    # Kiem tra tat ca 36 tests
  python verify_softmax_results.py --n 4096           # Chi kiem tra N=4096
  python verify_softmax_results.py --pattern P_MIX    # Chi kiem tra pattern P_MIX
  python verify_softmax_results.py --verbose          # In chi tiet top sai so
  python verify_softmax_results.py --csv report.csv   # Xuat bao cao CSV
"""

import argparse
import math
import os
import re
from typing import Dict, List, Optional, Tuple

# Ngung sai so mac dinh (khop voi tb_softmax_top.sv)
DEFAULT_ABS_TOL_LSB = 2.0   # 2 LSB sai so tuyet doi cho phep
DEFAULT_REL_TOL     = 0.04  # 4% sai so tuong doi
DEFAULT_SUM_TOL     = 0.04  # Tong khong vuot 1.0 + 0.04

WRAP_PATTERNS = {"B_ALL_MAX", "B_ALL_MIN", "B_EXTREME_MIX"}


def to_signed_16(val: int) -> int:
    """Chuyen so nguyen 16-bit unsigned sang signed (bu 2)."""
    val &= 0xFFFF
    if val >= 0x8000:
        val -= 0x10000
    return val


def pre_wrap(x_signed: int) -> int:
    """
    Mo phong phep nhan x * log2(e) o pre_process.sv, cat 16 bit.
    data_mul = x + (x>>>2) + (x>>>3) + (x>>>4) + (x>>>8) + (x>>>12)
    """
    x = x_signed
    m = x + (x >> 2) + (x >> 3) + (x >> 4) + (x >> 8) + (x >> 12)
    return to_signed_16(m & 0xFFFF)


def compute_ideal_softmax(x_vec: List[float]) -> List[float]:
    """
    Tinh softmax ly tuong (double precision float64) co tru max tranh overflow.
    y[i] = exp(x[i] - max(x)) / sum(exp(x - max(x)))
    """
    max_x = max(x_vec)
    exp_vals = [math.exp(val - max_x) for val in x_vec]
    sum_exp = sum(exp_vals)
    return [e / sum_exp for e in exp_vals]


def compute_wrap_softmax(x_raw_signed: List[int]) -> List[float]:
    """
    Tinh softmax theo gia tri x da qua pre_process wrap (nhan log2(e) roi cat 16 bit).
    y[i] = 2^(xw[i] - max(xw)) / sum(2^(xw - max(xw)))
    """
    xw_vals = [pre_wrap(val) / 4096.0 for val in x_raw_signed]
    max_xw = max(xw_vals)
    pow2_vals = [2.0 ** (xw - max_xw) for xw in xw_vals]
    sum_pow2 = sum(pow2_vals)
    return [p / sum_pow2 for p in pow2_vals]


def load_hex_file(filepath: str) -> List[int]:
    """Doc file hex, bo qua cac dong comment '//'."""
    vals = []
    with open(filepath, 'r', encoding='utf-8') as f:
        for line in f:
            line = line.strip()
            if not line or line.startswith("//"):
                continue
            vals.append(int(line, 16))
    return vals


def evaluate_test(
    vec_path: str,
    res_path: str,
    pattern: str,
    n: int,
    abs_tol_lsb: float = DEFAULT_ABS_TOL_LSB,
    rel_tol: float = DEFAULT_REL_TOL,
    sum_tol: float = DEFAULT_SUM_TOL,
) -> Dict:
    """
    Doc du lieu va danh gia sai so giua HW output va Golden Softmax.
    """
    # 1. Doc input vector
    raw_in = load_hex_file(vec_path)
    if len(raw_in) != n:
        raise ValueError(f"Do dai file input {vec_path} ({len(raw_in)}) != N ({n})")

    signed_in = [to_signed_16(val) for val in raw_in]
    float_in = [val / 4096.0 for val in signed_in]

    # 2. Doc HW result
    raw_res = load_hex_file(res_path)
    if len(raw_res) != n:
        raise ValueError(f"Do dai file result {res_path} ({len(raw_res)}) != N ({n})")

    hw_float = [val / 32768.0 for val in raw_res]
    sum_hw = sum(hw_float)

    # 3. Tinh toan Golden Softmax
    p_ideal = compute_ideal_softmax(float_in)
    p_wrap  = compute_wrap_softmax(signed_in)

    is_wrap_pattern = pattern in WRAP_PATTERNS
    p_ref = p_wrap if is_wrap_pattern else p_ideal

    # 4. Tinh sai so tung phan tu
    max_err_lsb = 0.0
    sum_err_lsb = 0.0
    max_err_ideal_lsb = 0.0
    max_rel_err_pct = 0.0
    bad_count = 0
    max_err_idx = 0
    err_details = []

    for i in range(n):
        y_hw_lsb  = float(raw_res[i])
        ref_lsb   = p_ref[i] * 32768.0
        ideal_lsb = p_ideal[i] * 32768.0

        err_lsb       = abs(y_hw_lsb - ref_lsb)
        err_ideal_lsb = abs(y_hw_lsb - ideal_lsb)

        sum_err_lsb += err_lsb
        if err_lsb > max_err_lsb:
            max_err_lsb = err_lsb
            max_err_idx = i

        if err_ideal_lsb > max_err_ideal_lsb:
            max_err_ideal_lsb = err_ideal_lsb

        # Tinh sai so tuong doi cho cac phan tu co gia tri ref >= 16 LSB
        if ref_lsb >= 16.0:
            rel = err_lsb / ref_lsb
            if rel > max_rel_err_pct:
                max_rel_err_pct = rel

        # Kiem tra nguong sai so
        tol = abs_tol_lsb + rel_tol * ref_lsb
        if err_lsb > tol:
            bad_count += 1

        err_details.append({
            "idx": i,
            "x_hex": f"0x{raw_in[i]:04X}",
            "x_val": float_in[i],
            "hw_hex": f"0x{raw_res[i]:04X}",
            "hw_float": hw_float[i],
            "ref_float": p_ref[i],
            "ideal_float": p_ideal[i],
            "err_lsb": err_lsb,
            "err_ideal_lsb": err_ideal_lsb,
        })

    avg_err_lsb = sum_err_lsb / n
    sum_dev = sum_hw - 1.0

    # Tieu chi PASS
    sum_ok = sum_dev <= sum_tol
    tol_ok = (bad_count == 0)
    passed = sum_ok and tol_ok

    # Sap xep top sai so
    err_details.sort(key=lambda item: item["err_lsb"], reverse=True)

    return {
        "n": n,
        "pattern": pattern,
        "passed": passed,
        "ref_type": "wrap" if is_wrap_pattern else "ideal",
        "sum_hw": sum_hw,
        "sum_dev": sum_dev,
        "max_err_lsb": max_err_lsb,
        "avg_err_lsb": avg_err_lsb,
        "max_err_ideal_lsb": max_err_ideal_lsb,
        "max_rel_pct": max_rel_err_pct * 100.0,
        "bad_count": bad_count,
        "max_err_idx": max_err_idx,
        "top_errors": err_details[:5],
    }


def main():
    parser = argparse.ArgumentParser(
        description="Golden Model kiem tra sai so ket qua Softmax Top"
    )
    parser.add_argument(
        "--results_dir",
        type=str,
        default=r"D:\pyprojects\test_results",
        help="Thu muc chua cac file ket qua res_N<n>_<pat>.hex",
    )
    parser.add_argument(
        "--vectors_dir",
        type=str,
        default=r"D:\pyprojects\test_vectors",
        help="Thu muc chua cac file dau vao vec_N<n>_<pat>.hex",
    )
    parser.add_argument(
        "--n",
        type=int,
        default=None,
        choices=[4096, 8192, 16384, 32768],
        help="Loc theo kich thuoc N",
    )
    parser.add_argument(
        "--pattern",
        type=str,
        default=None,
        help="Loc theo ten pattern (VD: P_MIX, B_EDGE_SAFE,...)",
    )
    parser.add_argument(
        "--abs_tol",
        type=float,
        default=DEFAULT_ABS_TOL_LSB,
        help=f"Nguong sai so tuyet doi LSB (mac dinh {DEFAULT_ABS_TOL_LSB})",
    )
    parser.add_argument(
        "--rel_tol",
        type=float,
        default=DEFAULT_REL_TOL,
        help=f"Nguong sai so tuong doi (mac dinh {DEFAULT_REL_TOL})",
    )
    parser.add_argument(
        "--verbose",
        "-v",
        action="store_true",
        help="In chi tiet top phan tu co sai so lon nhat",
    )
    parser.add_argument(
        "--csv",
        type=str,
        default=None,
        help="Duong dan xuat bao cao ket qua ra file CSV",
    )

    args = parser.parse_args()

    if not os.path.isdir(args.results_dir):
        print(f"[ERROR] Thu muc ket qua khong ton tai: {args.results_dir}")
        return

    if not os.path.isdir(args.vectors_dir):
        print(f"[ERROR] Thu muc vector dau vao khong ton tai: {args.vectors_dir}")
        return

    # Tim cac file res_N<n>_<pattern>.hex
    res_files = [f for f in os.listdir(args.results_dir) if f.startswith("res_") and f.endswith(".hex")]
    if not res_files:
        print(f"[WARN] Khong tim thay file ket qua nao trong {args.results_dir}")
        return

    # Loc va sap xep file
    tests_to_run = []
    pattern_regex = re.compile(r"^res_N(\d+)_(.+)\.hex$")

    for rf in res_files:
        m = pattern_regex.match(rf)
        if not m:
            continue
        n_val = int(m.group(1))
        pat_val = m.group(2)

        if args.n and n_val != args.n:
            continue
        if args.pattern and pat_val != args.pattern:
            continue

        vec_filename = f"vec_N{n_val}_{pat_val}.hex"
        vec_path = os.path.join(args.vectors_dir, vec_filename)
        res_path = os.path.join(args.results_dir, rf)

        if not os.path.exists(vec_path):
            print(f"[WARN] Khong tim thay file input tuong ung: {vec_path}")
            continue

        tests_to_run.append((n_val, pat_val, vec_path, res_path))

    # Sap xep theo N roi theo pattern
    tests_to_run.sort(key=lambda t: (t[0], t[1]))

    print("=" * 105)
    print("                GOLDEN MODEL VERIFICATION: SOFTMAX HARDWARE VS IDEAL")
    print(f"  Vectors Dir : {args.vectors_dir}")
    print(f"  Results Dir : {args.results_dir}")
    print(f"  Tong so tests: {len(tests_to_run)}")
    print(f"  Nguong tol   : ABS_TOL = {args.abs_tol} LSB, REL_TOL = {args.rel_tol*100:.1f}%, SUM_TOL = {DEFAULT_SUM_TOL*100:.1f}%")
    print("=" * 105)

    header = (
        f"{'N':>6} | {'Pattern':<16} | {'Ref':<5} | {'Status':<6} | "
        f"{'MaxErr(LSB)':>11} | {'AvgErr(LSB)':>11} | {'MaxRel(%)':>9} | "
        f"{'Sum HW':>8} | {'BadCnt':>6}"
    )
    print(header)
    print("-" * 105)

    total_passed = 0
    results_list = []

    for n_val, pat_val, vec_path, res_path in tests_to_run:
        res = evaluate_test(
            vec_path=vec_path,
            res_path=res_path,
            pattern=pat_val,
            n=n_val,
            abs_tol_lsb=args.abs_tol,
            rel_tol=args.rel_tol,
        )
        results_list.append(res)

        status_str = "PASS" if res["passed"] else "FAIL"
        if res["passed"]:
            total_passed += 1

        line = (
            f"{res['n']:6d} | {res['pattern']:<16} | {res['ref_type']:<5} | {status_str:<6} | "
            f"{res['max_err_lsb']:11.2f} | {res['avg_err_lsb']:11.4f} | {res['max_rel_pct']:8.2f}% | "
            f"{res['sum_hw']:8.5f} | {res['bad_count']:6d}"
        )
        print(line)

        # In chi tiet neu bat verbose hoac neu test bi FAIL
        if args.verbose or not res["passed"]:
            print(f"       -> [Top 3 Max Error] tai test N={n_val} {pat_val}:")
            for rank, item in enumerate(res["top_errors"][:3], 1):
                print(
                    f"          #{rank}: idx={item['idx']:<5} x={item['x_val']:+8.4f} ({item['x_hex']}) "
                    f"hw={item['hw_float']:.6f} ({item['hw_hex']}) ref={item['ref_float']:.6f} "
                    f"ideal={item['ideal_float']:.6f} -> Err = {item['err_lsb']:.2f} LSB"
                )

    print("-" * 105)
    print(f"TONG KET: {total_passed}/{len(tests_to_run)} tests PASSED. ({len(tests_to_run) - total_passed} FAILED)")
    print("=" * 105)

    # Xuat file CSV neu duoc yeu cau
    if args.csv:
        try:
            with open(args.csv, 'w', encoding='utf-8') as f:
                f.write("N,Pattern,Ref_Type,Status,Max_Err_LSB,Avg_Err_LSB,Max_Err_Ideal_LSB,Max_Rel_Pct,Sum_HW,Sum_Dev,Bad_Count\n")
                for r in results_list:
                    status = "PASS" if r["passed"] else "FAIL"
                    f.write(
                        f"{r['n']},{r['pattern']},{r['ref_type']},{status},"
                        f"{r['max_err_lsb']:.4f},{r['avg_err_lsb']:.6f},{r['max_err_ideal_lsb']:.4f},"
                        f"{r['max_rel_pct']:.4f},{r['sum_hw']:.6f},{r['sum_dev']:.6f},{r['bad_count']}\n"
                    )
            print(f"-> Da xuat bao cao tong hop vao file: {os.path.abspath(args.csv)}")
        except Exception as e:
            print(f"[ERROR] Khong the ghi file CSV: {e}")


if __name__ == "__main__":
    main()

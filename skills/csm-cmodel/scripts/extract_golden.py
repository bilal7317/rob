#!/usr/bin/env python3
"""Decode golden vector files (.gvec or .gvec.gz) into readable tables.

For each file: the header comments, the register values of both match sets
(raw hex, decoded value, meaning in physical units), a kernel summary, and the
level-1 results of every test (PASS, MOMENTS, RESULT).

Usage: python3 extract_golden.py assets/golden/drive_8m.gvec.gz [...] > out.md
"""
import gzip
import sys

SET_FIELDS = [  # name, offset, words, signed
    ("n_beams", 0x00, 1, True), ("beam0", 0x01, 1, False), ("beam_inc_q32", 0x02, 2, False),
    ("range_to_cell_q32", 0x04, 2, False), ("pose_to_cell_q32", 0x06, 2, False),
    ("cell_to_pose_q16", 0x08, 2, False), ("roi_side", 0x0A, 1, True), ("kernel_half", 0x0B, 1, True),
    ("cell_max", 0x0C, 1, False), ("same_side", 0x0D, 1, True), ("same_side_min_d2_q32", 0x0E, 2, True),
    ("coarse.n_xy", 0x10, 1, True), ("coarse.xy_start_q16", 0x11, 2, True), ("coarse.xy_step", 0x13, 1, True),
    ("coarse.n_ang", 0x14, 1, True), ("coarse.ang_start", 0x15, 1, False), ("coarse.ang_step", 0x16, 1, False),
    ("fine.n_xy", 0x18, 1, True), ("fine.xy_start_q16", 0x19, 2, True), ("fine.xy_step", 0x1B, 1, True),
    ("fine.n_ang", 0x1C, 1, True), ("fine.ang_start", 0x1D, 1, False), ("fine.ang_step", 0x1E, 1, False),
    ("n_expand", 0x20, 1, True),
    ("exp_n_ang[0]", 0x21, 1, True), ("exp_n_ang[1]", 0x22, 1, True), ("exp_n_ang[2]", 0x23, 1, True),
    ("exp_n_ang[3]", 0x24, 1, True), ("exp_ang_start[0]", 0x25, 1, False), ("exp_ang_start[1]", 0x26, 1, False),
    ("exp_ang_start[2]", 0x27, 1, False), ("exp_ang_start[3]", 0x28, 1, False),
    ("zero_score", 0x2A, 2, True), ("dist_coef_q48", 0x2C, 2, True), ("dist_min_q15", 0x2E, 1, True),
    ("ang_coef_q48", 0x30, 2, True), ("ang_min_q15", 0x32, 1, True), ("cov_band", 0x34, 2, True),
]
TURN = 2 ** 32


def deg(v):
    v = v - TURN if v >= 2 ** 31 else v
    return f"{v * 360.0 / TURN:.6f} deg"


def meaning(name, v):
    if name == "beam0" or "ang_start" in name or "ang_step" in name:
        return deg(v)
    if name == "beam_inc_q32":
        return f"{v * 360.0 / 2 ** 64:.6f} deg"
    if name == "range_to_cell_q32":
        return f"{v / 2 ** 32:.10f} cells per range count"
    if name == "pose_to_cell_q32":
        return f"{v / 2 ** 32:.10f} cells per pose count"
    if name == "cell_to_pose_q16":
        return f"{v / 2 ** 16:.4f} pose counts per cell"
    if "xy_start_q16" in name:
        return f"{v / 65536:.5f} cells"
    if name == "same_side_min_d2_q32":
        return f"{v / 2 ** 32:.4f} cells^2"
    if name.endswith("_q15"):
        return f"{v / 32768:.6f}"
    return ""


def read(path):
    op = gzip.open if path.endswith(".gz") else open
    with op(path, "rt") as f:
        return f.read().splitlines()


def main():
    for path in sys.argv[1:]:
        lines = read(path)
        print(f"## {path.split('/')[-1]}\n")
        regs = {}
        first_regs = None
        tests = []
        cur = None
        for ln in lines:
            if ln.startswith("#"):
                print(f"    {ln[1:].strip()}")
            elif ln.startswith("W "):
                a, d = (int(x, 16) for x in ln[2:].split())
                regs[a] = d
            elif ln.startswith("T "):
                if first_regs is None:
                    first_regs = dict(regs)
                cur = {"name": ln[2:], "ev": []}
                tests.append(cur)
            elif ln.startswith("X ") and cur is not None:
                ev = ln[2:]
                if ev.startswith(("PASS", "MOMENTS", "RESULT", "GRID")):
                    cur["ev"].append(ev)
        print()
        rg = first_regs or regs
        print(f"Scan filter: range_min = {rg.get(5, 0)}, range_max = {rg.get(6, 0)} (range counts)\n")
        print("| Register | Set 0 (normal) | Set 1 (loop) | Set 0 meaning | Set 1 meaning |")
        print("|---|---|---|---|---|")
        for name, off, words, signed in SET_FIELDS:
            vals = []
            for s in range(2):
                b = 0x100 + 0x40 * s + off
                v = rg.get(b, 0) | ((rg.get(b + 1, 0) << 32) if words == 2 else 0)
                bits = 32 * words
                if signed and v >= 2 ** (bits - 1):
                    v -= 2 ** bits
                vals.append(v)
            hexs = [f"{v & (2 ** (32 * words) - 1):0{8 * words}x}" for v in vals]
            print(f"| {name} | {vals[0]} (0x{hexs[0]}) | {vals[1]} (0x{hexs[1]}) | "
                  f"{meaning(name, vals[0] & (2 ** (32 * words) - 1) if not signed else vals[0])} | "
                  f"{meaning(name, vals[1] & (2 ** (32 * words) - 1) if not signed else vals[1])} |")
        for s in range(2):
            h = rg.get(0x100 + 0x40 * s + 0x0B, 0)
            ks = 2 * h + 1
            k = [rg.get(0x1000 + 0x800 * s + i, 0) for i in range(ks * ks)]
            print(f"\nKernel set {s}: {ks} x {ks}, centre {k[h * ks + h]}, corner {k[0]}, "
                  f"sum {sum(k)}, row through the centre: {k[h * ks:h * ks + ks]}")
        print("\n| Test | Level-1 results |\n|---|---|")
        for t in tests:
            print(f"| {t['name']} | {'<br>'.join(t['ev'])} |")
        print()


if __name__ == "__main__":
    main()

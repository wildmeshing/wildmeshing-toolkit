"""Ordered rod-shell pipeline: simwild, surface offsets/bijection, global offsets,
native prism construction, then radius and AMIPS. No mesh-specific branches.
"""

import argparse
from pathlib import Path


def parser():
    p = argparse.ArgumentParser(description=__doc__)
    g = p.add_mutually_exclusive_group(required=True)
    g.add_argument("--scene", type=Path, help="simwild inputs/configuration JSON")
    g.add_argument("--input", type=Path, help="already executed simwild embedding")
    g.add_argument("--prepared-input", type=Path, help="existing completed 2D bijective checkpoint")
    p.add_argument("--source-rod", type=Path)
    p.add_argument("--source-sheet", type=Path)
    p.add_argument("--sheet-tag", default="sheet")
    p.add_argument("--rod-tag", default="rod")
    p.add_argument("--output", type=Path, required=True)
    p.add_argument("--radius", type=float, required=True)
    p.add_argument("--shell-half-thickness", type=float, required=True)
    p.add_argument("--carrier-tolerance", type=float, default=0.01)
    p.add_argument("--radius-iterations", type=int, default=30)
    p.add_argument("--quality-time-limit", type=float, default=40.0)
    p.add_argument("--no-amips", action="store_true")
    p.add_argument("--resume", action="store_true")
    p.add_argument("--surface-degree", type=int, choices=[8, 10], default=8)
    return p


def run(args):
    from reoriented_pipeline import run as run_reoriented

    return run_reoriented(args)


if __name__ == "__main__":
    run(parser().parse_args())

#!/usr/bin/env python3
"""Derive frozen g=.005 development-only scales from supported 201x4 errors."""
from __future__ import annotations

import argparse
import hashlib
import json
import os
from pathlib import Path

from episode_evaluation import evaluate_development


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--observations", type=Path, required=True)
    parser.add_argument("--profiles", type=Path, required=True)
    parser.add_argument("--export", type=Path, required=True)
    parser.add_argument("--protocol", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    if args.output.exists():
        raise FileExistsError(f"refuse existing development scale artifact: {args.output}")
    protocol = json.loads(args.protocol.read_text())
    result = evaluate_development(args.observations, args.profiles, args.export, protocol)
    result["seed_support_draft_sha256"] = hashlib.sha256(args.protocol.read_bytes()).hexdigest()
    with args.output.open("x") as output:
        json.dump(result, output, indent=2, allow_nan=False)
        output.write("\n")
        output.flush()
        os.fsync(output.fileno())
    print(json.dumps({"pass": True, "scenes": list(result["episodes"]),
                      "frames": result["frame_count"], "g": result["model_g_m_s_5_2"],
                      "H": result["model_H_s"]}, indent=2))


if __name__ == "__main__":
    main()

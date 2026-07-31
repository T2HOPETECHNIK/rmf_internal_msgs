#!/usr/bin/env python3
"""Re-base the CSSD_MC-L1 level onto Full_Level_1_Layout_800dpi_aligned_V1.png"""

import re
import shutil
import sys
from pathlib import Path

YAML = Path("src/SNW-CGH/cgh_maps/maps/cgh/updated_cgh_deploy.building.yaml")
LEVEL = "CSSD_MC-L1"
NEW_DRAWING = "Full_Level_1_Layout_800dpi_aligned_V1.png"

SCALE = 1.372326
TX = 7832.843
TY = 4938.303

NUM = r"[-+]?(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][-+]?\d+)?"
BRACKET_XY = re.compile(rf"^(\s*-\s*\[\s*)({NUM})(\s*,\s*)({NUM})(.*)$")
FEATURE_XY = re.compile(rf"^(.*?\bx:\s*)({NUM})(.*?\by:\s*)({NUM})(.*)$")


def fx(v):
    return round(SCALE * float(v) + TX, 6)


def fy(v):
    return round(SCALE * float(v) + TY, 6)


def main():
    if not YAML.exists():
        sys.exit(f"Not found: {YAML.resolve()}")

    text = YAML.read_text()

    # Refuse to run twice: a second pass would transform already-transformed
    # coordinates and overwrite the backup with unrecoverable data.
    if re.search(
        rf"^  {re.escape(LEVEL)}:$.*?^      filename: {re.escape(NEW_DRAWING)}$",
        text,
        re.MULTILINE | re.DOTALL,
    ):
        sys.exit(f"{LEVEL} already points at {NEW_DRAWING} - refusing to re-run.")

    backup = YAML.with_suffix(".yaml.before_L1_rebase")
    if backup.exists():
        sys.exit(f"Backup already exists: {backup} - move it aside first.")
    shutil.copy2(YAML, backup)
    print(f"Backup written to {backup}")

    out = []
    in_level = False
    section = None
    awaiting_filename = False
    counts = {"vertices": 0, "fiducials": 0, "features": 0, "drawing": 0}

    for line in text.splitlines(keepends=True):
        body = line.rstrip("\n")
        nl = "\n" if line.endswith("\n") else ""
        stripped = body.strip()
        ind = len(body) - len(body.lstrip(" "))

        if re.match(rf"^  {re.escape(LEVEL)}:\s*$", body):
            in_level, section = True, None
            out.append(line)
            continue

        if in_level and ind <= 2 and stripped.endswith(":"):
            in_level, section = False, None

        if not in_level:
            out.append(line)
            continue

        if awaiting_filename and stripped.startswith("filename:"):
            out.append(f"{' ' * ind}filename: {NEW_DRAWING}{nl}")
            awaiting_filename = False
            counts["drawing"] += 1
            continue

        if ind == 4 and stripped == "drawing:":
            awaiting_filename, section = True, None
            out.append(line)
            continue

        if ind == 4 and stripped in ("vertices:", "fiducials:", "features:"):
            section = stripped[:-1]
            out.append(line)
            continue

        if section and stripped and ind <= 4:
            section = None

        # Entries sit at indent 6. Layer sub-features at indent 10 are already
        # in new-map coordinates and must not be touched.
        if section and ind == 6 and stripped.startswith("-"):
            pattern = BRACKET_XY if section in ("vertices", "fiducials") else FEATURE_XY
            m = pattern.match(body)
            if m:
                out.append(
                    f"{m.group(1)}{fx(m.group(2))}{m.group(3)}{fy(m.group(4))}{m.group(5)}{nl}"
                )
                counts[section] += 1
                continue

        out.append(line)

    YAML.write_text("".join(out))

    print(f"Level: {LEVEL}")
    print(f"Transform: x*{SCALE}+{TX}, y*{SCALE}+{TY}")
    for key, value in counts.items():
        print(f"  {key}: {value}")


if __name__ == "__main__":
    main()
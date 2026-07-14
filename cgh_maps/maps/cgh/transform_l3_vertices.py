#!/usr/bin/env python3

from pathlib import Path
import re
import sys

# OLD -> NEW no-rotation transform
SCALE = 1.390944965
TX = 8042.162809
TY = 4355.975419

DEFAULT_LEVEL_NAME = "CSSD_MC-L3_2"

NUMBER = r"[-+]?(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][-+]?\d+)?"

# Matches vertex lines like:
#       - [2038.69, 2943.615, 0, ""]
vertex_line_re = re.compile(
    rf"^(\s*-\s*\[\s*)({NUMBER})(\s*,\s*)({NUMBER})(.*)$"
)

def leading_spaces(line):
    return len(line) - len(line.lstrip(" "))

def transform_xy(x_old, y_old):
    x_new = SCALE * float(x_old) + TX
    y_new = SCALE * float(y_old) + TY
    return round(x_new, 6), round(y_new, 6)

def main():
    if len(sys.argv) < 3:
        print("Usage:")
        print("  python3 transform_vertices_no_install.py input.building.yaml output.building.yaml")
        print("")
        print("Optional:")
        print("  python3 transform_vertices_no_install.py input.building.yaml output.building.yaml LEVEL_NAME")
        sys.exit(1)

    input_file = Path(sys.argv[1])
    output_file = Path(sys.argv[2])
    level_name = sys.argv[3] if len(sys.argv) >= 4 else DEFAULT_LEVEL_NAME

    lines = input_file.read_text().splitlines(keepends=True)

    output_lines = []

    in_target_level = False
    target_level_indent = None

    in_vertices = False
    vertices_indent = None

    transformed_count = 0

    level_pattern = re.compile(rf"^(\s*){re.escape(level_name)}:\s*$")

    for line in lines:
        raw_line = line.rstrip("\n")
        newline = "\n" if line.endswith("\n") else ""

        stripped = raw_line.strip()
        indent = leading_spaces(raw_line)

        # Detect target level
        level_match = level_pattern.match(raw_line)
        if level_match:
            in_target_level = True
            target_level_indent = len(level_match.group(1))
            in_vertices = False
            vertices_indent = None
            output_lines.append(line)
            continue

        # Exit target level when another same/higher-level block starts
        if in_target_level and stripped and indent <= target_level_indent:
            in_target_level = False
            in_vertices = False
            vertices_indent = None

        # Detect the exact vertices block inside target level
        if in_target_level and stripped == "vertices:":
            in_vertices = True
            vertices_indent = indent
            output_lines.append(line)
            continue

        # Exit vertices block when another key at same/higher indent starts
        if in_vertices and stripped and indent <= vertices_indent and not stripped.startswith("-"):
            in_vertices = False
            vertices_indent = None

        # Transform only vertex entries
        if in_vertices:
            match = vertex_line_re.match(raw_line)
            if match:
                prefix = match.group(1)
                old_x = match.group(2)
                separator = match.group(3)
                old_y = match.group(4)
                suffix = match.group(5)

                new_x, new_y = transform_xy(old_x, old_y)

                new_line = f"{prefix}{new_x}{separator}{new_y}{suffix}{newline}"
                output_lines.append(new_line)
                transformed_count += 1
                continue

        # Everything else is untouched
        output_lines.append(line)

    output_file.write_text("".join(output_lines))

    print("Done.")
    print(f"Level transformed: {level_name}")
    print(f"Vertices transformed: {transformed_count}")
    print("Fiducials unchanged.")
    print("Doors, lanes, walls, floors, and measurements unchanged.")
    print(f"Output file: {output_file}")

if __name__ == "__main__":
    main()
#!/usr/bin/env python3
"""Compare two expanded URDFs and check the refactored source files."""

import argparse
import difflib
from pathlib import Path
import re
import sys
import xml.etree.ElementTree as ET


CONTROL_PLUGIN = re.compile(r"(?:lib)?(?:gazebo|gz|ign)_ros2_control(?:-system)?(?:\.so(?:\.\d+)*)?")


def is_control(element):
    tag = element.tag.rsplit("}", 1)[-1]
    return tag == "ros2_control" or (
        tag == "plugin" and CONTROL_PLUGIN.fullmatch(Path(element.get("filename", "")).name)
    )


def read_xml(path, *, original=False, expanded=False):
    try:
        events = ET.iterparse(path, events=("start", "comment"))
        for event, node in events:
            if event == "comment":
                if not original and ":" in node.text:
                    raise ValueError(f"{path} contains a colon in XML comment {node.text.strip()!r}")
                continue
            if expanded and "/xacro}" in node.tag:
                raise ValueError(f"{path} still contains unexpanded Xacro instructions")
            if not original and is_control(node):
                raise ValueError(f"{path} still contains ros2_control in {node.tag} {node.attrib}")
    except ET.ParseError as error:
        raise ValueError(f"{path} contains invalid XML ({error})") from error
    root = events.root
    if expanded and root.tag != "robot":
        raise ValueError(f"{path} must be a complete URDF with a robot root element")
    return root


def remove_control(root):
    for parent in root.iter():
        for child in list(parent):
            if is_control(child):
                parent.remove(child)
            elif child.tag == "gazebo" and len(child) and all(map(is_control, child)):
                parent.remove(child)


def normalized_lines(root):
    for node in root.iter():
        if node.text and node.text.isspace():
            node.text = None
        if node.tail and node.tail.isspace():
            node.tail = None
        node.attrib = dict(sorted(node.attrib.items()))
    ET.indent(root)
    return ET.tostring(root, encoding="unicode").splitlines(keepends=True)


def check_sources(paths):
    for path in paths:
        if path.is_dir():
            files = sorted(p for p in path.rglob("*") if p.suffix in {".urdf", ".xacro"} and p.is_file())
            if not files:
                raise ValueError(f"No URDF or Xacro source files found in {path}")
        else:
            files = [path]
        for source in files:
            read_xml(source)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("before", type=Path, help="original expanded URDF")
    parser.add_argument("after", type=Path, help="refactored expanded URDF")
    parser.add_argument("sources", type=Path, nargs="+", help="refactored XML files or URDF directories")
    args = parser.parse_args()
    try:
        if args.before.samefile(args.after):
            raise ValueError("Use separate files for the baseline and the result")
        before = read_xml(args.before, original=True, expanded=True)
        after = read_xml(args.after, expanded=True)
        check_sources(args.sources)
        remove_control(before)
        expected, actual = normalized_lines(before), normalized_lines(after)
        if expected != actual:
            diff = difflib.unified_diff(expected, actual, "original without ros2_control", str(args.after))
            print("".join(diff), file=sys.stderr)
            return 1
    except (OSError, ValueError) as error:
        print(error, file=sys.stderr)
        return 1
    print("The URDFs match after removing ros2_control. Source checks passed.")
    return 0


if __name__ == "__main__":
    sys.exit(main())

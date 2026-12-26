#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 Centered Solutions, LLC
# SPDX-License-Identifier: Apache-2.0
"""Check that docs/configuration.md lists every build setting, and only those.

A firmware project's rosette_config.cmake may set only the names
docs/configuration.md lists (cmake/rosette_config.cmake reads its table rows),
so a setting missing from the page cannot be set, and a row for a setting the
build no longer reads documents nothing.

A setting is a name the CMake sources declare for a user to set: a cache entry
that is neither INTERNAL nor FORCEd, an option(), or a value a board.cmake
sets for its board. The page may also list names the build reads without
declaring them (such as ROSETTE_BOARD_DIRS); each listed name must appear
somewhere in the CMake sources.

Usage:
    tools/style/check_settings_documented.py
"""

import pathlib
import re
import sys

ROOT = pathlib.Path(__file__).resolve().parents[2]
DOC = ROOT / "docs" / "configuration.md"

SOURCE_GLOBS = [
    "CMakeLists.txt",
    "cmake/*.cmake",
    "ports/*/*/*.cmake",
    "boards/*/*.cmake",
    "boards/common/*/*.cmake",
    "rmw_rosette/cmake/*.cmake",
    "examples/*/CMakeLists.txt",
    "examples/*/*/CMakeLists.txt",
]

CALL = re.compile(r"^\s*(set|option)\(\s*([A-Z][A-Z0-9_]*)\b((?:[^()]|\([^()]*\))*)\)", re.M)
ROW = re.compile(r"^\| `([A-Za-z0-9_]+)`", re.M)


def cmake_sources():
    for pattern in SOURCE_GLOBS:
        yield from sorted(ROOT.glob(pattern))


def declared_settings(sources):
    """Returns the setting names the sources declare."""
    names = set()
    for path in sources:
        is_board = path.name == "board.cmake"
        for kind, name, body in CALL.findall(path.read_text()):
            if kind == "option":
                names.add(name)
            elif "CACHE" in body and "INTERNAL" not in body and ("FORCE" not in body or is_board):
                names.add(name)
            elif is_board and "PARENT_SCOPE" in body:
                names.add(name)

    return names


def main():
    sources = list(cmake_sources())
    text = "\n".join(path.read_text() for path in sources)
    documented = set(ROW.findall(DOC.read_text()))
    declared = declared_settings(sources)
    status = 0

    for name in sorted(declared - documented):
        print(f"{name}: declared in the CMake sources but not listed in docs/configuration.md")
        status = 1

    for name in sorted(documented):
        if not re.search(rf"\b{name}\b", text):
            print(f"{name}: listed in docs/configuration.md but not read by the CMake sources")
            status = 1

    return status


if __name__ == "__main__":
    sys.exit(main())

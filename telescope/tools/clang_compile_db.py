#!/usr/bin/env python3
"""Write a clang-compatible copy of the ESP-IDF compile database.

ESP-IDF compiles with the Xtensa GCC toolchain. Its compile commands carry GCC-only
flags (some inside @response files, e.g. -mlongcalls and a picolibc -specs file) that
clang-based tools reject, and the C/C++ library headers are found through GCC's
built-in search path. This script expands the response files, drops GCC-only flags,
and adds GCC's include search path explicitly so clang-tidy can parse the sources.
Clang targets Xtensa for Xtensa GCC commands: ESP-IDF's headers choose their
architecture code from the compiler's target (no __XTENSA__ means RISC-V) and assume
32-bit pointers.

Usage: clang_compile_db.py <input compile_commands.json> <output compile_commands.json>
"""

import json
import pathlib
import shlex
import subprocess
import sys

GCC_ONLY_PREFIXES = (
    "-mlongcalls",
    "-fno-shrink-wrap",
    "-fstrict-volatile-bitfields",
    "-fno-tree-switch-conversion",
    "-fno-jump-tables",
    "-fdiagnostics-color",
    "-fmacro-prefix-map=",
    "-specs=",
    "-gdwarf",
    "-ggdb",
)


def gcc_include_dirs(compiler: str, flags: list[str]) -> list[str]:
    """Return the compiler's built-in #include <...> search path for these flags."""
    stderr = subprocess.run(
        [compiler, *flags, "-E", "-x", "c++", "-", "-v"],
        input="",
        capture_output=True,
        text=True,
        check=True,
    ).stderr.splitlines()
    start = stderr.index("#include <...> search starts here:") + 1
    end = stderr.index("End of search list.")
    return [line.strip() for line in stderr[start:end]]


def clang_target(compiler: str) -> str:
    """Clang --target flag matching the GCC toolchain that compiled the entry."""
    if "xtensa" in pathlib.Path(compiler).name:
        return "--target=xtensa-esp-elf"
    return "--target=x86_64-unknown-linux-gnu"


def expand_response_files(args: list[str]) -> list[str]:
    expanded = []
    for arg in args:
        if arg.startswith("@"):
            expanded += shlex.split(pathlib.Path(arg[1:]).read_text())
        else:
            expanded.append(arg)
    return expanded


def main() -> None:
    source, target = map(pathlib.Path, sys.argv[1:3])
    entries = json.loads(source.read_text())
    include_cache: dict[tuple[str, ...], list[str]] = {}
    converted = []

    for entry in entries:
        args = entry.get("arguments") or shlex.split(entry["command"])
        compiler, rest = args[0], args[1:]
        response_files = tuple(a for a in rest if a.startswith("@"))
        key = (compiler, *response_files)
        if key not in include_cache:
            include_cache[key] = gcc_include_dirs(compiler, list(response_files))

        flags = [f for f in expand_response_files(rest) if not f.startswith(GCC_ONLY_PREFIXES)]
        system_includes = [arg for d in include_cache[key] for arg in ("-isystem", d)]
        converted.append(
            {
                "directory": entry["directory"],
                "file": entry["file"],
                "arguments": [
                    "clang++",
                    clang_target(compiler),
                    "-nostdinc",
                    "-nostdinc++",
                    *system_includes,
                    *flags,
                ],
            }
        )

    target.parent.mkdir(parents=True, exist_ok=True)
    target.write_text(json.dumps(converted, indent=1))


if __name__ == "__main__":
    main()

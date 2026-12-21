"""Write python/aeroweave/_capi.py from core/include/aeroweave.h.

    python tools/gen_capi.py

The header is the contract: constants, struct layouts and function signatures
are generated from it, so Python cannot drift away. Only what the header uses
is understood. Anything else is an error, never silently skipped:

    #define AW_NAME <integer>              -> AW_NAME = <integer>
    typedef struct aw_x aw_x;              -> opaque: aw_x* is c_void_p
    typedef struct { fields } aw_x;        -> class aw_x(ctypes.Structure)
    AW_API <type> aw_name(<parameters>);   -> SIGNATURES["aw_name"]

Types: int, int32_t, int64_t, uint64_t, double, an earlier struct, void (return only).
Pointers: const char* -> c_char_p, void* and opaque* -> c_void_p,
T* -> POINTER(T).
"""

import argparse
import re
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
HEADER = ROOT / "core" / "include" / "aeroweave.h"
OUTPUT = ROOT / "python" / "aeroweave" / "_capi.py"

SCALARS = {"int": "ctypes.c_int", "int32_t": "ctypes.c_int32",
           "int64_t": "ctypes.c_int64", "uint64_t": "ctypes.c_uint64",
           "double": "ctypes.c_double"}

_NAME = r"[A-Za-z_]\w*"
_COMMENT = re.compile(r"/\*.*?\*/|//[^\n]*", re.S)
_DEFINE = re.compile(r"#\s*define\s+(AW_\w+)(.*)")
_INTEGER = re.compile(r"\(?\s*(-?(?:0[xX][0-9a-fA-F]+|[1-9]\d*|0))\s*\)?")
# `extern "C" {` and its closing brace only matter to C++.
_EXTERN = re.compile(r'extern\s+"C"\s*\{')
_OPAQUE = re.compile(rf"typedef\s+struct\s+({_NAME})\s+\1\s*;")
_STRUCT = re.compile(rf"typedef\s+struct\s*\{{([^{{}}]*)\}}\s*({_NAME})\s*;")
_PROTOTYPE = re.compile(rf"AW_API\s+([\w\s*]+?)\b({_NAME})\s*\(([^()]*)\)\s*;")
_FIELD = re.compile(rf"({_NAME})\s+({_NAME}(?:\s*,\s*{_NAME})*)")
_TYPE = re.compile(rf"(const\s+)?({_NAME})\s*(\*?)")


class HeaderError(ValueError):
    """The header holds something the generator does not understand."""


def parse(text):
    """(constants, structs, functions) found in the header text.

    constants: [(name, value text)]
    structs:   [(name, [(field, ctypes type)])]
    functions: [(name, return type, [argument types])]
    """
    text = _COMMENT.sub(" ", text.replace("\\\n", " "))
    constants, code = [], []
    for line in text.splitlines():
        if not line.lstrip().startswith("#"):
            code.append(line)
            continue
        define = _DEFINE.match(line.strip())
        if not define or define[1] == "AW_API":
            continue
        value = _INTEGER.fullmatch(define[2].strip())
        if not value:
            raise HeaderError(f"{define[1]} is not an integer constant: {define[2].strip()!r}")
        constants.append((define[1], value[1]))

    code, externs = _EXTERN.subn(" ", "\n".join(code))
    code = code.rstrip()
    for _ in range(externs):
        if not code.endswith("}"):
            raise HeaderError('extern "C" block is not closed at the end of the header')
        code = code[:-1].rstrip()

    opaque, structs, functions = set(), [], []
    known = dict(SCALARS)        # C type name -> ctypes expression
    at = 0
    while code[at:].strip():
        at += len(code[at:]) - len(code[at:].lstrip())
        if found := _OPAQUE.match(code, at):
            opaque.add(found[1])
        elif found := _STRUCT.match(code, at):
            structs.append((found[2], _fields(found[2], found[1], known)))
            known[found[2]] = found[2]
        elif found := _PROTOTYPE.match(code, at):
            returns, name, parameters = found[1].strip(), found[2], found[3].strip()
            result = None if returns == "void" else _type(returns, known, opaque, name)
            arguments = []
            if parameters not in ("", "void"):
                for parameter in parameters.split(","):
                    # Everything before the parameter's name is its type.
                    split = re.fullmatch(rf"(.*?[\s*])({_NAME})", parameter.strip(), re.S)
                    if not split:
                        raise HeaderError(f"{name}: cannot read parameter {parameter.strip()!r}")
                    arguments.append(_type(split[1].strip(), known, opaque, name))
            functions.append((name, result, arguments))
        else:
            raise HeaderError("cannot read this part of the header: "
                              + " ".join(code[at:at + 80].split()))
        at = found.end()
    return constants, structs, functions


def _fields(struct, body, known):
    fields = []
    for declaration in body.split(";"):
        declaration = declaration.strip()
        if not declaration:
            continue
        found = _FIELD.fullmatch(declaration)
        if not found or found[1] not in known:
            raise HeaderError(f"{struct}: cannot read field {' '.join(declaration.split())!r}")
        fields += [(name.strip(), known[found[1]]) for name in found[2].split(",")]
    return fields


def _type(c_type, known, opaque, function):
    """The ctypes expression for a parameter or return type."""
    found = _TYPE.fullmatch(c_type)
    if found:
        const, base, pointer = found.groups()
        if not pointer:
            if base in known:
                return known[base]
        elif base == "char" and const:
            return "ctypes.c_char_p"
        elif base == "void" or base in opaque:
            return "ctypes.c_void_p"
        elif base in known:
            return f"ctypes.POINTER({known[base]})"
    raise HeaderError(f"{function}: unknown type {c_type!r}")


def generate(text):
    """The contents of _capi.py for this header text."""
    constants, structs, functions = parse(text)
    version = dict(constants).get("AW_API_VERSION")
    if version is None:
        raise HeaderError("AW_API_VERSION is missing")

    out = ["# Generated from core/include/aeroweave.h: do not edit, run tools/gen_capi.py",
           '"""The engine\'s C API for ctypes: constants, structs and function signatures."""',
           "",
           "import ctypes",
           "",
           f"API_VERSION = {version}",
           ""]
    out += [f"{name} = {value}" for name, value in constants]
    for name, fields in structs:
        out += ["", "", f"class {name}(ctypes.Structure):", "    _fields_ = ["]
        out += [f'        ("{field}", {kind}),' for field, kind in fields]
        out += ["    ]"]
    out += ["", "",
            "STRUCTS = ("]
    out += [f"    {name}," for name, _ in structs]
    out += [")",
            "",
            "# name: (restype, [argtypes])",
            "SIGNATURES = {"]
    for name, result, arguments in functions:
        out += [f'    "{name}": (', f"        {result},",
                f"        [{', '.join(arguments)}]),"]
    out += ["}", ""]
    return "\n".join(out)


def main():
    argparse.ArgumentParser(description=__doc__.splitlines()[0]).parse_args()
    text = generate(HEADER.read_text(encoding="utf-8"))
    OUTPUT.write_text(text, encoding="utf-8", newline="\n")
    print(f"wrote {OUTPUT.relative_to(ROOT)}")


if __name__ == "__main__":
    main()

"""Builds the browser lab into one file, lab/dist/lab.html.

    python lab/build.py            engine (needs Emscripten in C:/emsdk) and page
    python lab/build.py --page     page only, with the engine built before

The engine goes to build/lab/. See lab/README.md.
"""

import argparse
import base64
import json
import os
import re
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
OUT = ROOT / "build" / "lab"
sys.path.insert(0, str(ROOT / "v3" / "phase0" / "web"))

# In this order: each may use the ones before it.
CORE = ("engine.js", "sha256.js", "scenes.js", "pilots.js", "run.js", "why.js", "link.js")
PAGE = ("view.js", "sandbox.js", "ui.js")
MESH = ROOT / "viewer" / "drone-mesh.js"      # the replay viewer's drone model, drawn here too
# What ends up in a command must be the same everywhere: only these are exact.
EXACT = {"sqrt", "abs", "min", "max", "floor", "ceil", "trunc", "sign", "imul"}
CHECKED = ("scenes.js", "pilots.js", "run.js", "why.js")


def check_maths():
    for name in CHECKED:
        text = re.sub(r"//[^\n]*", "", (HERE / "src" / name).read_text(encoding="utf-8"))
        used = set(re.findall(r"\bMath\.(\w+)", text)) - EXACT
        other = re.findall(r"\b(?:Date|performance)\b|\*\*|%=?\s*[\d.]*\.\d", text)
        if used or other:
            sys.exit(f"{name} uses what differs between machines: {sorted(used)} {other}")


def build_engine(jobs):
    import build_web as web
    em = web.Emscripten(os.environ.get("EMSDK_DIR") or "C:/emsdk")
    objects = OUT / "obj"
    objects.mkdir(parents=True, exist_ok=True)
    flags = [*web.COMPILE, "-DAW_BUILD_DLL", "-I", ROOT / "core" / "include", "-I",
             ROOT / "core" / "src"]
    sources = [*sorted((ROOT / "core" / "src").glob("*.cpp")), HERE / "src" / "extra.cpp"]
    with ThreadPoolExecutor(jobs) as pool:
        list(pool.map(lambda s: em.run([*flags, "-c", s, "-o", objects / (s.stem + ".o")]), sources))
    structs, constants, functions = web.parse_header()
    program = OUT / "layout.cpp"
    program.write_text(web.layout_program(structs, constants), encoding="utf-8", newline="\n")
    em.run([*flags, program, "-sENVIRONMENT=node", "-o", OUT / "layout_print.js"])
    layout = json.loads(subprocess.run([web.node(), str(OUT / "layout_print.js")], check=True,
                                       capture_output=True, text=True).stdout)
    (OUT / "layout.js").write_text(
        "globalThis.Lab = { layout: " + json.dumps(
            {"AW": layout["constants"], "LAYOUT": layout["structs"]}, separators=(",", ":"))
        + " };\n", encoding="utf-8", newline="\n")
    extra = ["lab_" + f for f in ("sin", "cos", "atan2", "hypot", "exp", "log")]
    exports = ",".join("_" + f for f in [*functions, *extra, "malloc", "free"])
    em.run([*(objects / (s.stem + ".o") for s in sources), *web.LINK, web.ENGINE_STACK,
            "--no-entry", "-sMODULARIZE=1", "-sEXPORT_NAME=createAeroweave", "-sSINGLE_FILE=1",
            "-sENVIRONMENT=web,node", "-sFILESYSTEM=0", "-sEXPORTED_FUNCTIONS=" + exports,
            "-sEXPORTED_RUNTIME_METHODS=HEAPU8,UTF8ToString,stringToUTF8,lengthBytesUTF8",
            "-o", OUT / "engine_wasm.js"])
    # The maths alone, for the visitor's controller, which must not get the engine.
    em.run([*flags, HERE / "src" / "extra.cpp", *web.LINK[:1], "--no-entry", "-sSTANDALONE_WASM=1",
            "-sFILESYSTEM=0", "-sEXPORTED_FUNCTIONS=" + ",".join("_" + f for f in extra),
            "-o", OUT / "maths.wasm"])
    maths = base64.b64encode((OUT / "maths.wasm").read_bytes()).decode()
    with open(OUT / "layout.js", "a", encoding="utf-8", newline="\n") as out:
        out.write(f'Lab.mathsWasm = "{maths}";\n')


def core_text():
    """Everything Node needs: engine, layout and the files that never touch the page."""
    parts = [OUT / "engine_wasm.js", OUT / "layout.js", *(HERE / "src" / n for n in CORE)]
    return "\n".join(p.read_text(encoding="utf-8") for p in parts)


def build_page():
    core = core_text()
    (OUT / "core.js").write_text(core + "\nmodule.exports = globalThis.Lab;\n", encoding="utf-8",
                                 newline="\n")
    page = HERE / "src" / "page.html"
    if not page.exists():
        return None
    # The mesh comes after view.js: core_from_page.js cuts the page where view.js begins.
    files = [HERE / "src" / n for n in PAGE]
    files.insert(1, MESH)
    script = "\n".join([core, *(f.read_text(encoding="utf-8") for f in files)])
    script = script.replace("</script", "<\\/script")
    text = page.read_text(encoding="utf-8")
    css = (HERE / "src" / "lab.css").read_text(encoding="utf-8")
    text = text.replace("/*CSS*/", css).replace("/*SCRIPT*/", script)
    target = HERE / "dist" / "lab.html"
    target.parent.mkdir(exist_ok=True)
    target.write_text(text, encoding="utf-8", newline="\n")
    return target


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--page", action="store_true", help="do not build the engine again")
    parser.add_argument("--jobs", type=int, default=5)
    args = parser.parse_args()
    check_maths()
    if not args.page:
        build_engine(args.jobs)
    page = build_page()
    if page:
        print(f"{page}: {page.stat().st_size / 1e6:.2f} MB")


if __name__ == "__main__":
    main()

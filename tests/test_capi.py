"""The generated C API (tools/gen_capi.py): up to date, strict about the header,
and laid out like the C++ compiler lays out the structs."""

import ctypes
import json
import pathlib
import sys
import unittest

ROOT = pathlib.Path(__file__).resolve().parents[1]
for folder in ("python", "tools"):
    sys.path.insert(0, str(ROOT / folder))

import gen_capi
from aeroweave import _capi, cengine, types

LAYOUT = ROOT / "build" / "struct_layout.json"
REGENERATE = "run python tools/gen_capi.py"


class TestGenerated(unittest.TestCase):
    def test_up_to_date(self):
        expected = gen_capi.generate(gen_capi.HEADER.read_text(encoding="utf-8"))
        self.assertEqual(gen_capi.OUTPUT.read_text(encoding="utf-8"), expected, REGENERATE)

    def test_every_declaration_is_there(self):
        header = gen_capi.HEADER.read_text(encoding="utf-8")
        functions = [line for line in header.splitlines() if line.startswith("AW_API ")]
        self.assertEqual(len(_capi.SIGNATURES), len(functions))
        self.assertEqual(len(_capi.STRUCTS), header.count("typedef struct {"))

    def test_used_by_the_wrapper(self):
        self.assertEqual(cengine.API_VERSION, _capi.AW_API_VERSION)
        self.assertIs(cengine._Obs, _capi.aw_obs)
        self.assertIs(cengine._Command, _capi.aw_command)
        # Every constant the header shares with types.py has the header's value.
        shared = [name for name in vars(_capi)
                  if name.startswith("AW_") and hasattr(types, name[3:])]
        self.assertGreater(len(shared), 25)
        for name in shared:
            self.assertEqual(getattr(types, name[3:]), getattr(_capi, name), name)

    def test_unpack_formats_match_the_structs(self):
        for struct_type, layout in cengine._LAYOUTS.items():
            self.assertEqual(layout.size, ctypes.sizeof(struct_type), struct_type.__name__)
        size = ctypes.sizeof(_capi.aw_neighbour)
        self.assertEqual(cengine._OBSERVER.size, size)
        self.assertEqual(cengine._SEEN.size, size)
        # A Neighbour is an aw_neighbour with the model 3 fields at the end.
        self.assertEqual([name for name, _ in _capi.aw_neighbour._fields_[1:]],
                         list(types.Neighbour._fields[:6]))
        self.assertEqual(sorted(name for name, _ in _capi.aw_neighbour3._fields_[1:]),
                         sorted(types.Neighbour._fields))


class TestParser(unittest.TestCase):
    HEADER = """
        #define AW_API_VERSION 1  /* one */
        #define AW_BAD -2
        typedef struct aw_world aw_world;
        typedef struct { int32_t id; double x, y; } aw_a;
        typedef struct { aw_a a; uint64_t n; } aw_b;
        AW_API const char* aw_name(void);
        AW_API int aw_get(aw_world* w, const aw_b* in,
                          void* buf, double* out, const void* data);
        AW_API void aw_free(aw_world* w);
    """

    def test_constructs(self):
        constants, structs, functions = gen_capi.parse(self.HEADER)
        self.assertEqual(constants, [("AW_API_VERSION", "1"), ("AW_BAD", "-2")])
        self.assertEqual(structs, [
            ("aw_a", [("id", "ctypes.c_int32"), ("x", "ctypes.c_double"),
                      ("y", "ctypes.c_double")]),
            ("aw_b", [("a", "aw_a"), ("n", "ctypes.c_uint64")])])
        self.assertEqual(functions, [
            ("aw_name", "ctypes.c_char_p", []),
            ("aw_get", "ctypes.c_int",
             ["ctypes.c_void_p", "ctypes.POINTER(aw_b)", "ctypes.c_void_p",
              "ctypes.POINTER(ctypes.c_double)", "ctypes.c_void_p"]),
            ("aw_free", None, ["ctypes.c_void_p"])])

    def test_what_it_does_not_know_is_an_error(self):
        for extra in ("typedef struct { float x; } aw_c;",
                      "typedef struct { int32_t v[4]; } aw_c;",
                      "typedef struct { double* p; } aw_c;",
                      "typedef enum { AW_X } aw_e;",
                      "int aw_forgot_the_macro(void);",
                      "AW_API int aw_f(float x);",
                      "AW_API aw_a** aw_f(void);",
                      "#define AW_SCALE 1.5"):
            with self.subTest(extra), self.assertRaises(gen_capi.HeaderError):
                gen_capi.parse(self.HEADER + "\n" + extra + "\n")


class TestLayout(unittest.TestCase):
    def test_matches_the_compiler(self):
        if not LAYOUT.exists():
            self.skipTest("no build/struct_layout.json (run build.ps1 -Test)")
        compiled = json.loads(LAYOUT.read_text(encoding="utf-8"))
        ours = {}
        for struct_type in _capi.STRUCTS:
            fields = {name: {"offset": getattr(struct_type, name).offset,
                             "size": getattr(struct_type, name).size}
                      for name, _ in struct_type._fields_}
            ours[struct_type.__name__] = {"size": ctypes.sizeof(struct_type),
                                          "fields": fields}
        self.assertEqual(ours, compiled,
                         "ctypes and C++ layouts differ (header changed? run "
                         "tools/gen_capi.py, update core/tests/test_layout.cpp, "
                         "build.ps1 -Test)")


if __name__ == "__main__":
    unittest.main()

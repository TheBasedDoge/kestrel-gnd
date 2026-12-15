#!/usr/bin/env python3
"""Generate kestrel-air's src/setting_domains_air.h from the
ground descriptor table (system/air/setting_descriptors.hpp),
the single source for the six tranche-1 enum domains:
byte_cap, strip_overlap, e2e_ts, queue_reorder, predict_mcs,
decode_defer.

The descriptor is C++; rather than parse it (a second, driftable
reading of the same facts), this script compiles a tiny dump
program against the descriptor header and formats its output.
Host dev tool only: needs a C++ compiler ($CXX, else c++/g++).

Usage (from the kestrel-gnd checkout):
  python3 tools/gen_setting_domains.py \
      --out <kestrel-air>/src/setting_domains_air.h
  python3 tools/gen_setting_domains.py --check \
      --out <kestrel-air>/src/setting_domains_air.h
--check is the diff gate: exit 1 (with a unified diff) when the
checked-in air header differs from what the descriptor
generates. Without --out, the header goes to stdout.
"""
import argparse
import difflib
import os
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

DUMP_CPP = r"""
#include <cstdio>
#include "system/air/setting_descriptors.hpp"
using namespace air::setting_desc;
int main() {
    for (int i = 0; i < kDescriptorCount; ++i) {
        const Descriptor& d = kDescriptors[i];
        std::printf("D\t%s\t%s\t%s\t%d\t%s\t%d\t%d\t%d\t%d\t%s\n",
                    d.id_name, d.menu_id, d.settings_key,
                    d.default_value,
                    d.capability ? d.capability : "",
                    d.visibility == Visibility::AlwaysHeld ? 0 : 1,
                    d.cam_field, d.sky_cmd, d.actuates ? 1 : 0,
                    d.migration);
        for (int j = 0; j < d.domain_count; ++j)
            std::printf("C\t%s\t%d\t%s\n", d.id_name,
                        d.domain[j].value, d.domain[j].label);
    }
    return 0;
}
"""


def load_descriptors(descriptor: Path):
    # descriptor is <gnd>/system/air/setting_descriptors.hpp;
    # the include root is <gnd>.
    root = descriptor.resolve().parents[2]
    cxx = os.environ.get("CXX") or shutil.which("c++") or shutil.which("g++")
    if not cxx:
        sys.exit("gen_setting_domains: no C++ compiler ($CXX/c++/g++)")
    with tempfile.TemporaryDirectory() as td:
        src = Path(td) / "dump.cpp"
        exe = Path(td) / "dump"
        src.write_text(DUMP_CPP)
        subprocess.run(
            [cxx, "-std=c++17", "-I", str(root), str(src), "-o", str(exe)],
            check=True)
        out = subprocess.run([str(exe)], check=True,
                             capture_output=True, text=True).stdout
    descs, by_name = [], {}
    for line in out.splitlines():
        f = line.split("\t")
        if f[0] == "D":
            d = dict(id_name=f[1], menu_id=f[2], key=f[3],
                     default=int(f[4]), capability=f[5],
                     visibility=int(f[6]), cam_field=int(f[7]),
                     sky_cmd=int(f[8]), actuates=int(f[9]),
                     migration=f[10], domain=[])
            descs.append(d)
            by_name[d["id_name"]] = d
        elif f[0] == "C":
            by_name[f[1]]["domain"].append((int(f[2]), f[3]))
    if len(descs) != 6:
        sys.exit(f"gen_setting_domains: expected 6 descriptors, got {len(descs)}")
    return descs


def c_str(s):
    return '"' + s.replace("\\", "\\\\").replace('"', '\\"') + '"'


def render(descs):
    lines = [
        "/* GENERATED FILE - do not edit by hand.",
        " * Source of truth: kestrel-gnd system/air/setting_descriptors.hpp",
        " * (settings single-source tranche 1: byte_cap, strip_overlap,",
        " * e2e_ts, queue_reorder, predict_mcs, decode_defer).",
        " * Regen / diff gate, from the kestrel-gnd checkout:",
        " *   python3 tools/gen_setting_domains.py \\",
        " *       --out <kestrel-air>/src/setting_domains_air.h",
        " *   python3 tools/gen_setting_domains.py --check \\",
        " *       --out <kestrel-air>/src/setting_domains_air.h",
        " * Domain facts only: actuation semantics stay hand code.",
        " * Coercion is identity-else-0 for all six (garbage ->",
        " * OFF/default, never clamped to a non-zero cell). Rows with",
        " * sky_cmd -1 are ground-only: the air unit must never",
        " * receive them; their domains are listed so both ends",
        " * enumerate the same six settings. */",
        "#pragma once",
        "",
        "/* Identity-else-0 over a generated domain. */",
        "static inline int ka_setting_domain_coerce(const int *vals,",
        "                                           int count, int value) {",
        "    int i;",
        "    for (i = 0; i < count; i++)",
        "        if (vals[i] == value) return value;",
        "    return 0;",
        "}",
        "",
    ]
    for d in descs:
        name = d["id_name"]
        upper = name.upper()
        vals = ", ".join(str(v) for v, _ in d["domain"])
        labels = ", ".join(c_str(l) for _, l in d["domain"])
        lines += [
            f"/* {d['menu_id']} ({d['key']}): {d['migration']} */",
            f"#define KA_SETTING_{upper}_COUNT {len(d['domain'])}",
            f"#define KA_SETTING_{upper}_DEFAULT {d['default']}",
            f"#define KA_SETTING_{upper}_SKY_CMD "
            + (f"0x{d['sky_cmd']:02x}" if d["sky_cmd"] >= 0 else "-1"),
            f"#define KA_SETTING_{upper}_ACTUATES {d['actuates']}",
            f"static const int ka_setting_{name}_vals"
            f"[KA_SETTING_{upper}_COUNT] = {{ {vals} }};",
            f"static const char *const ka_setting_{name}_labels"
            f"[KA_SETTING_{upper}_COUNT] = {{ {labels} }};",
            f"static const char *const ka_setting_{name}_capability = "
            + (c_str(d["capability"]) if d["capability"] else "0") + ";",
            f"static inline int ka_setting_{name}_coerce(int value) {{",
            f"    return ka_setting_domain_coerce(ka_setting_{name}_vals,",
            f"                                    KA_SETTING_{upper}_COUNT, value);",
            "}",
            "",
        ]
    return "\n".join(lines)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--descriptor", type=Path,
                    default=Path(__file__).resolve().parent.parent
                    / "system/air/setting_descriptors.hpp")
    ap.add_argument("--out", type=Path, default=None,
                    help="air header path (default: stdout)")
    ap.add_argument("--check", action="store_true",
                    help="diff gate: fail if --out differs from generated")
    args = ap.parse_args()
    generated = render(load_descriptors(args.descriptor))
    if args.check:
        if not args.out:
            sys.exit("gen_setting_domains: --check needs --out")
        current = args.out.read_text() if args.out.exists() else ""
        if current == generated:
            print(f"gen_setting_domains: {args.out} up to date")
            return 0
        diff = difflib.unified_diff(
            current.splitlines(keepends=True),
            generated.splitlines(keepends=True),
            fromfile=str(args.out), tofile="generated")
        sys.stdout.writelines(diff)
        print("gen_setting_domains: STALE - regen with "
              f"tools/gen_setting_domains.py --out {args.out}",
              file=sys.stderr)
        return 1
    if args.out:
        args.out.write_text(generated)
        print(f"gen_setting_domains: wrote {args.out}")
    else:
        sys.stdout.write(generated)
    return 0


if __name__ == "__main__":
    sys.exit(main())

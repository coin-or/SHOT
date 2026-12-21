#!/usr/bin/env python3
"""Reproduce the AMPL MP or MC++ subset from a checksum-pinned archive.

Usage: python3 scripts/vendor-reader-dependencies.py {ampl,mc++} archive.tar.gz
Downloads are deliberately separate; source URLs/checksums are in versions.json.
"""

import argparse
import hashlib
import json
from pathlib import Path
import re
import shutil
import subprocess
import tempfile


# SHOT's changes to MC++, applied after each import. cos() and tan() convert the number of periods to an int, which
# overflows (undefined behavior) for bounds above about 6.7e9, e.g. SHOT's artificial bounds, and then give wrong
# intervals. For large bounds a double cannot resolve the period anyway, so cos() returns [-1, 1] and tan() throws, as
# for an interval that contains a pole. The products of bounds in the multiplications give not a number for a zero
# times an infinite bound, which std::min and std::max drop depending on the order of their arguments, e.g.,
# [0, inf] * [0, 1] = [0, 0]. The product is zero instead, as in interval arithmetic, so that the result is [0, inf].
MCPP_PATCHES = [
    (
        "  const int k    = std::ceil(-(1. + I._l / PI) / 2.);  // -pi <= xL+2*k*pi < pi\n",
        "  if (!(std::fabs(I._l) <= 1e8 && std::fabs(I._u) <= 1e8)) return Interval(-1., 1.);  // SHOT\n"
        "  const double k = std::ceil(-(1. + I._l / PI) / 2.);  // -pi <= xL+2*k*pi < pi\n",
    ),
    (
        "  const int k    = std::ceil(-0.5 - I._l / PI);  // -pi/2 <= xL+k*pi < pi/2\n",
        "  if (!(std::fabs(I._l) <= 1e8 && std::fabs(I._u) <= 1e8))  // SHOT\n"
        "    throw Interval::Exceptions(Interval::Exceptions::TAN);\n"
        "  const double k = std::ceil(-0.5 - I._l / PI);  // -pi/2 <= xL+k*pi < pi/2\n",
    ),
    (
        "  Interval&\n  operator*=(double const& c)\n  {\n    _l *= c;\n    _u *= c;\n",
        "  // A zero times an infinite bound is zero, as in interval arithmetic, instead of not a number, which  // SHOT\n"
        "  // std::min and std::max would drop depending on the order of their arguments  // SHOT\n"
        "  static double\n"
        "  _mul(double a, double b)  // SHOT\n"
        "  {\n"
        "    return (a == 0. || b == 0.) ? 0. : a * b;  // SHOT\n"
        "  }\n"
        "  Interval&\n"
        "  operator*=(double const& c)\n"
        "  {\n"
        "    _l = _mul(_l, c);  // SHOT\n"
        "    _u = _mul(_u, c);  // SHOT\n",
    ),
    (
        "    double tmp = std::min(std::min(_l * I._l, _l * I._u),\n"
        "                          std::min(_u * I._l, _u * I._u));\n"
        "    _u         = std::max(std::max(_l * I._l, _l * I._u),\n"
        "                          std::max(_u * I._l, _u * I._u));\n",
        "    double tmp = std::min(std::min(_mul(_l, I._l), _mul(_l, I._u)),  // SHOT\n"
        "                          std::min(_mul(_u, I._l), _mul(_u, I._u)));  // SHOT\n"
        "    _u         = std::max(std::max(_mul(_l, I._l), _mul(_l, I._u)),  // SHOT\n"
        "                          std::max(_mul(_u, I._l), _mul(_u, I._u)));  // SHOT\n",
    ),
    (
        "operator*(double const& c, Interval const& I)\n"
        "{\n"
        "  return Interval(c >= 0 ? c * I._l : c * I._u, c >= 0 ? c * I._u : c * I._l);\n",
        "operator*(double const& c, Interval const& I)\n"
        "{\n"
        "  return Interval(c >= 0 ? Interval::_mul(c, I._l) : Interval::_mul(c, I._u),  // SHOT\n"
        "                  c >= 0 ? Interval::_mul(c, I._u) : Interval::_mul(c, I._l));  // SHOT\n",
    ),
    (
        "operator*(Interval const& I, double const& c)\n"
        "{\n"
        "  return Interval(c >= 0 ? c * I._l : c * I._u, c >= 0 ? c * I._u : c * I._l);\n",
        "operator*(Interval const& I, double const& c)\n"
        "{\n"
        "  return Interval(c >= 0 ? Interval::_mul(c, I._l) : Interval::_mul(c, I._u),  // SHOT\n"
        "                  c >= 0 ? Interval::_mul(c, I._u) : Interval::_mul(c, I._l));  // SHOT\n",
    ),
    (
        "  return Interval(std::min(std::min(I1._l * I2._l, I1._l * I2._u),\n"
        "                           std::min(I1._u * I2._l, I1._u * I2._u)),\n"
        "                  std::max(std::max(I1._l * I2._l, I1._l * I2._u),\n"
        "                           std::max(I1._u * I2._l, I1._u * I2._u)));\n",
        "  return Interval(std::min(std::min(Interval::_mul(I1._l, I2._l), Interval::_mul(I1._l, I2._u)),  // SHOT\n"
        "                           std::min(Interval::_mul(I1._u, I2._l), Interval::_mul(I1._u, I2._u))),  // SHOT\n"
        "                  std::max(std::max(Interval::_mul(I1._l, I2._l), Interval::_mul(I1._l, I2._u)),  // SHOT\n"
        "                           std::max(Interval::_mul(I1._u, I2._l), Interval::_mul(I1._u, I2._u))));  // SHOT\n",
    ),
]


# MP's posix.h undefines __STRICT_ANSI__ for MinGW, which in C++ mode breaks the __float128 limits of libstdc++. MinGW-w64
# declares the POSIX functions without this, so only Cygwin keeps the workaround.
AMPL_PATCHES = [
    (
        "#if defined(__MINGW32__) || defined(__CYGWIN__)\n",
        "// MinGW-w64 declares the POSIX functions without this, and undefining\n"
        "// __STRICT_ANSI__ in C++ mode breaks the __float128 limits of libstdc++.\n"
        "#if defined(__CYGWIN__)\n",
    ),
]


def patch_ampl(include):
    path = include / "mp/posix.h"
    text = path.read_text()
    for old, new in AMPL_PATCHES:
        if text.count(old) != 1:
            raise SystemExit(f"AMPL patch does not apply to {path}: {old.strip()}")
        text = text.replace(old, new)
    path.write_text(text)


def patch_mcpp(include):
    path = include / "interval.hpp"
    text = path.read_text()
    for old, new in MCPP_PATCHES:
        if text.count(old) != 1:
            raise SystemExit(f"MC++ patch does not apply to {path}: {old.strip()}")
        text = text.replace(old, new)
    path.write_text(text)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("dependency", choices=["ampl", "mc++"])
    parser.add_argument("archive", type=Path)
    args = parser.parse_args()
    root = Path(__file__).resolve().parents[1]
    manifest = json.loads((root / "ThirdParty/versions.json").read_text())
    expected = manifest["dependencies"][args.dependency]["source_sha256"]
    if hashlib.sha256(args.archive.read_bytes()).hexdigest() != expected:
        parser.error("archive checksum does not match ThirdParty/versions.json")
    with tempfile.TemporaryDirectory() as temporary:
        work = Path(temporary)
        # Only the exact trusted upstream archive passes the checksum above.
        subprocess.run(["tar", "-xzf", str(args.archive.resolve()), "-C", str(work)], check=True)
        (source,) = work.iterdir()
        stage = work / "vendor"
        stage.mkdir()
        if args.dependency == "mc++":
            (stage / "include").mkdir()
            for name in ("interval.hpp", "mcfunc.hpp", "mcop.hpp"):
                shutil.copyfile(source / "src/mc" / name, stage / "include" / name)
            shutil.copyfile(source / "LICENSE", stage / "LICENSE")
            shutil.copytree(source / "LICENSES", stage / "LICENSES")
            patch_mcpp(stage / "include")
        else:
            seeds = [
                "src/" + name
                for name in (
                    "expr-info.cc",
                    "format.cc",
                    "nl-reader.cc",
                    "posix.cc",
                    "problem.cc",
                    "os.cc",
                    "expr.cc",
                    "sol.cc",
                )
            ]
            seeds += ["include/mp/" + name for name in ("nl.h", "problem.h", "nl-reader.h", "sol.h")]
            pending = [source / name for name in seeds]
            seen = set()
            while pending:
                path = pending.pop()
                if path in seen:
                    continue
                seen.add(path)
                target = stage / path.relative_to(source)
                target.parent.mkdir(parents=True, exist_ok=True)
                shutil.copyfile(path, target)
                for header in re.findall(r'^\s*#\s*include\s*[<"]([^">]+)[">]', path.read_text(), re.M):
                    for candidate in (path.parent / header, source / "include" / header, source / "src" / header):
                        if candidate.is_file():
                            pending.append(candidate)
                            break
            shutil.copyfile(source / "LICENSE.rst", stage / "LICENSE.rst")
            license_path = Path("thirdparty/gharveymn/small_vector/LICENSE")
            shutil.copyfile(source / license_path, stage / license_path)
            # Preserve SHOT's isolation of MP's legacy fmt from spdlog's fmt.
            # Rename both the namespace and macro/header-guard prefix.
            for path in stage.rglob("*"):
                if path.suffix in (".h", ".cc"):
                    text = re.sub(r"\bfmt\b", "fmtold", path.read_text())
                    text = re.sub(r"\bFMT_", "FMTOLD_", text)
                    path.write_text(text)
            patch_ampl(stage / "include")
        destination = root / "ThirdParty" / args.dependency
        shutil.rmtree(destination)
        shutil.copytree(stage, destination)


if __name__ == "__main__":
    main()

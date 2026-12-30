# Compiling SHOT

SHOT compiles on **Linux and macOS**, and natively on **Windows with MSVC**
or **MinGW-w64** using HiGHS or Cbc, with optional Ipopt support. This guide covers getting the source,
installing dependencies, configuring with CMake, building, and running the
test suite. The CI workflow `.github/workflows/build-workflow.yml` shows a
complete, tested build.

You do not need to compile SHOT to use it with the open-source solvers
HiGHS, Cbc and Ipopt: install SHOTpy with `pip install SHOTpy`, or download
the command-line program for Linux, macOS or Windows from the
[GitHub releases](https://github.com/coin-or/SHOT/releases) (see
[Prebuilt command-line packages](#prebuilt-command-line-packages) below).

> For a native Windows build with HiGHS, see the MSVC or MinGW-w64
> instructions below. WSL remains an alternative for Linux solver dependencies.

## Prebuilt command-line packages

Version-tag builds in `.github/workflows/wheels.yml` reuse the native executable
and shared libraries from the repaired CPython 3.11 wheel. They produce one
standalone archive for each of Linux x86_64, Linux ARM64, macOS ARM64, and
Windows x64. Python and pip are not required to run these packages. The solver
backends are HiGHS, Cbc, and Ipopt; commercial solvers and GAMS are excluded.
Linux packages require glibc 2.28 or newer, and macOS packages require macOS 15
or newer. Intel macOS packages are not built.

Download the archive and its `.sha256` checksum from the matching
[GitHub release](https://github.com/coin-or/SHOT/releases), extract it, and keep
the entire directory together. Run `./SHOT problem.osil` on Linux/macOS or
`SHOT.exe problem.osil` on Windows. On Unix, `SHOT` is a shell launcher for
`SHOTpy_bin/SHOT`; the original wheel library layout is preserved. On Windows,
all runtime DLLs are placed beside `SHOT.exe`, including the Visual C++ runtime
DLLs that wheel repair normally leaves to Python. These are copied from the
build toolchain's redistributable directory. Licenses are in `licenses/`.

## Getting the source

```bash
git clone https://github.com/coin-or/SHOT.git
cd SHOT
git submodule update --init --recursive
```

Only 5 of the directories under `ThirdParty/` are actual git submodules
(per `.gitmodules`): `spdlog`, `CppAD`, `pybind11`, `HiGHS`, `eigen`. The
rest (`ampl`, `argh`, `boost` — a trimmed header subset, not full Boost —
`mc++`, `tinyxml2`, `nlohmann`) are committed directly in the main repo, so
there's nothing extra to fetch for those.

Exact release pins, source checksums, and licenses are recorded in
[`ThirdParty/versions.json`](../ThirdParty/versions.json). See
[`ThirdParty/README.md`](../ThirdParty/README.md) for the vendoring procedures.
Boost is a coherent 1.92.0 header subset, and MC++ contains only its 5.1.0
interval arithmetic headers. The AMPL `.nl` reader uses selected AMPL MP 4.1.0
sources. CppAD's headers are installed into the build directory together with
its matching shared library when the bundled submodule is built; do not mix
those with a system CppAD header tree. A complete external CppAD
installation (matching headers and library) can be used instead by
configuring with `-DUSE_EXTERNAL_CPPAD=on`; the `CppAD` submodule can then
stay uninitialized.

**Note on CppAD**: `USE_EXTERNAL_CPPAD` is off by default. When it is on,
CMake searches the headers and the library `cppad_lib` of an installed
CppAD, version 20260000 or later. 20260000 is the version of the bundled
submodule and the only one SHOT is tested with. For an installation in
another location, set `-DCPPAD_ROOT=<prefix>`, which is searched before
`CMAKE_PREFIX_PATH`, the directories that pkg-config reports for `cppad`,
and the default locations; only the directories are taken from pkg-config,
not the other libraries that `cppad.pc` may require, e.g., a second Ipopt.
On macOS, e.g., `brew install cppad`. The directory of `cppad_lib` is added
to the runtime search paths of SHOT's library, program and Python module,
also when installed, since the external CppAD is not installed with SHOT
(see “Installing SHOT”).

**Note on HiGHS**: HiGHS is **not always included** — it's controlled like
any other solver by the `HAS_HIGHS` option (default `ON`, see “Configuring with CMake”).
When it's on (the default), CMake compiles HiGHS from source from the
local `ThirdParty/HiGHS` submodule, so run
`git submodule update --init --recursive` first. If that submodule
directory is empty/missing while `HAS_HIGHS=on`, CMake fails the configure
with a clear error telling you to initialize it. If you don't need HiGHS,
configure with `-DHAS_HIGHS=off` to skip it entirely (and skip
initializing that submodule) — this also noticeably shortens the build,
since HiGHS is compiled from scratch. To use a pre-built HiGHS instead of
compiling the submodule, configure with `-DUSE_EXTERNAL_HIGHS=on`; it is
found with the usual CMake package search (e.g. in the default prefixes, or
with `-Dhighs_DIR=<path>/lib/cmake/highs`).

## Installing dependencies

SHOT needs at least one MIP solver (Cbc, CPLEX, Gurobi, HiGHS, or SCIP). Primal NLP
subproblems use Ipopt, Uno, CONOPT, or a GAMS NLP solver when one is enabled,
and SHOT's built-in NLP solver otherwise.

Every optional dependency degrades gracefully: if
CMake can't find it, the corresponding `HAS_*` option is silently forced
back to `OFF` with a `message(WARNING ...)` rather than failing the
configure — always check the CMake output for
`"<solver> not found, setting HAS_<solver> to OFF"` lines to see what you
actually got, especially if `./SHOT --help` doesn't list a solver you
expected.

### Linux

Matches the packages installed in CI
(`.github/workflows/build-workflow.yml`):

```bash
sudo apt-get update
sudo apt-get install -y libc6-dev libbz2-dev zlib1g-dev liblapack-dev \
    libopenblas-dev libmumps-dev pkgconf
```

If your distro's packaged Cbc/Ipopt are too old or lack pkg-config files,
build them from source with [coinbrew](https://github.com/coin-or/coinbrew):

```bash
git clone https://github.com/coin-or/coinbrew
cd coinbrew
./coinbrew fetch Ipopt@releases/3.14.20 --no-prompt
./coinbrew build Ipopt@releases/3.14.20 --prefix=<SHOT>/ThirdParty/Ipopt --no-prompt --tests none
rm -rf build dist
./coinbrew fetch Cbc@releases/2.10.13 --no-prompt --no-third-party
./coinbrew build Cbc@releases/2.10.13 --prefix=<SHOT>/ThirdParty/Cbc --no-prompt --tests none --no-third-party --enable-cbc-parallel
```

`--enable-cbc-parallel` builds Cbc with thread support; without it Cbc ignores
`Dual.MIP.NumberOfThreads` and always runs single-threaded.

The `rm -rf build dist` between the two builds is required: coinbrew caches
the configure options in `build/`, and without removing it the Cbc build
reuses Ipopt's options (ASL and MUMPS enabled). Clp then installs a `clp.pc`
that requires `coinasl` and `coinmumps`, which `--no-third-party` never
builds, so the install step fails. For the same reason, delete `build/` and
`dist/` before rebuilding if a coinbrew build fails partway.

then point CMake at them with `-DCBC_DIR=<SHOT>/ThirdParty/Cbc
-DIPOPT_DIR=<SHOT>/ThirdParty/Ipopt` (see “Configuring with CMake”).

#### Uno (optional)

[Uno](https://github.com/cvanaret/Uno) is an alternative NLP solver for the
fixed-integer primal heuristic. It is off by default and has to be built from
source; there is no distribution package. SHOT requires Uno 3.0 or newer, whose
C API differs from that of earlier versions.

Building Uno requires a **Fortran compiler** and BLAS/LAPACK. Beyond that, Uno
needs at least one subproblem solver to be compiled into it, or it cannot solve
constrained NLPs at all:

* an **interior-point** method (the `ipopt` preset) needs MUMPS, HSL or SPRAL
  SSIDS — note that MUMPS has to provide `dmumps_c.h`, which the MUMPS shipped
  inside some Ipopt distributions does not;
* an **SQP** method (the `filtersqp` preset) needs BQPD or HiGHS.

Which of these is available matters for how much of SHOT's workload Uno can
take on: HiGHS refuses negative curvature outright, so an Uno built with only
HiGHS solves convex fixed NLPs but fails on the nonconvex ones that SHOT
frequently produces. BQPD, or an interior-point build with MUMPS or HSL, is the
better fit.

Uno installs neither a CMake package configuration file nor a pkg-config file,
so SHOT locates it with `cmake/FindUno.cmake` and the `UNO_DIR` cache variable.
A shared build is easiest, since a static `libuno.a` has to be linked together
with BLAS/LAPACK and the Fortran runtime.

```bash
git clone --branch v3.0.0 --depth 1 https://github.com/cvanaret/Uno
cmake -S Uno -B Uno/build -DCMAKE_BUILD_TYPE=Release -DBUILD_SHARED_LIBS=ON \
    -DBUILD_STATIC_LIBS=OFF -DCMAKE_INSTALL_PREFIX=<SHOT>/ThirdParty/Uno
cmake --build Uno/build -j && cmake --install Uno/build
```

then configure SHOT with `-DHAS_UNO=on -DUNO_DIR=<SHOT>/ThirdParty/Uno`.

If Uno reports `Found HIGHS` but then fails to compile with `'Highs.h' file not
found`, pass `-DHIGHS_INCLUDE_DIR=<path to the HiGHS headers>` as well: Uno
locates the HiGHS library and its headers independently. On macOS, a Homebrew
GCC also needs `-DCMAKE_SHARED_LINKER_FLAGS=-L$(brew --prefix gcc)/lib/gcc/current`
so that the linker finds `libgfortran`.

**Uno with MUMPS and Ipopt in the same build.** When MUMPS (or BQPD) is given to
Uno as static archives, a shared `libuno` exports all their symbols. Ipopt
usually has its own MUMPS, and the MUMPS libraries of e.g. Homebrew's Ipopt
leave most of their symbols to be looked up in all loaded libraries at runtime.
Since SHOT loads `libuno` before them, Ipopt's MUMPS then calls into Uno's copy,
which is another MUMPS version. This crashes Ipopt on larger NLPs, either with a
segmentation fault in `mumps_ginp94_elim_tree_` or with
`Internal error 3 in DMUMPS_ANA_DRIVER` and `MPI_ABORT called`, after which SHOT
exits without a result. Build Uno so that it does not export the symbols of the
archives:

```bash
# macOS: list the symbols of the archives and leave them out of libuno's exports
nm -gUj <MUMPS and BQPD archives> | grep -v -E ':$|^$' | sort -u > hidden-symbols.txt
cmake ... "-DCMAKE_SHARED_LINKER_FLAGS=-Wl,-unexported_symbols_list,$PWD/hidden-symbols.txt"

# Linux (GNU ld): hide the symbols of all static archives
cmake ... "-DCMAKE_SHARED_LINKER_FLAGS=-Wl,--exclude-libs,ALL"
```

where the archives are e.g. `libdmumps.a`, `libmumps_common.a`, `libmpiseq.a`,
`libpord.a` and `libbqpd.a`, and the flags are added to any other linker flags,
such as the `-L` for `libgfortran` above. Uno's own symbols, including its
`uno::MUMPSSolver`, stay exported, and `nm -gUj libuno.dylib | grep -c dmumps`
should then print 0. On macOS, SHOT also links Ipopt's MUMPS libraries before
`libuno` when it finds them next to Ipopt, which avoids the crash with a `libuno`
built without these flags. On Linux, Uno can instead use the MUMPS of Ipopt, so
that only one is loaded: when Ipopt was built with ThirdParty-Mumps, set
`MUMPS_INCLUDE_DIR` to `<Ipopt>/include/coin-or/mumps`, and `MUMPS_LIBRARY`,
`MUMPS_COMMON_LIBRARY`, `MUMPS_PORD_LIBRARY` and `MUMPS_MPISEQ_LIBRARY` all to
`<Ipopt>/lib/libcoinmumps.so`.

### Windows (MSVC)

Install Visual Studio Build Tools with the C++ build tools, Windows SDK,
and CMake/Ninja components. Open an **x64 Native Tools Command Prompt** and
run these commands from the SHOT source directory:

```bat
cmake -S . -B build-msvc -G Ninja -DCMAKE_BUILD_TYPE=Release ^
  -DHAS_HIGHS=ON -DHAS_CBC=OFF -DHAS_CPLEX=OFF -DHAS_GUROBI=OFF ^
  -DHAS_GAMS=OFF -DHAS_IPOPT=OFF -DHAS_UNO=OFF -DHAS_PYTHON=OFF ^
  -DCOMPILE_TESTS=ON
cmake --build build-msvc --parallel 4
ctest --test-dir build-msvc --output-on-failure --timeout 300 -E FullInstance
build-msvc\SHOT.exe test\data\alan.osil --mip=highs
```

This configuration builds the bundled HiGHS and CppAD with `cl`; it needs
neither WSL nor pkg-config. AMPL `.nl` and OSiL input remain enabled. No
external NLP solver is included; NLP subproblems use SHOT's built-in fallback.
To add Cbc and Ipopt, use the release packages described below.
GAMS 54, Gurobi, and Python bindings are supported as described below. Windows
builds with CPLEX have not been validated.

On MSVC, CMake stages CppAD's sources in the build directory and disables
its optional Eigen discovery there, avoiding upstream's unconditional
pkg-config requirement without changing the submodule. SHOT still uses its
bundled Eigen headers directly. CppAD is linked statically on Windows.
CMake generates `CppAD.h` in the build directory and installs it with the
public headers to keep the DLL's CppAD tape registry shared with C++ clients.

#### Adding Cbc and Ipopt

Download and extract these x64 MSVC release packages:

- [Ipopt 3.14.20](https://github.com/coin-or/Ipopt/releases/tag/releases%2F3.14.20):
  `Ipopt-3.14.20-win64-msvs2022-md.zip`.
- [Cbc 2.10.12](https://github.com/coin-or/Cbc/releases/tag/releases%2F2.10.12):
  `Cbc-releases.2.10.12-w64-msvc17-md.zip`.

`IPOPT_DIR` and `CBC_DIR` must point to the extracted directories containing
`include`, `lib`, and `bin`. Ipopt's archive has an extra enclosing directory.
The Cbc archive contains **static libraries built with `/MT`**, despite the
`md` in its filename. Select the matching runtime for SHOT and its bundled
dependencies with `CMAKE_MSVC_RUNTIME_LIBRARY=MultiThreaded`:

```bat
cmake -S . -B build-msvc-coin -G Ninja -DCMAKE_BUILD_TYPE=Release ^
  -DCMAKE_MSVC_RUNTIME_LIBRARY=MultiThreaded ^
  -DHAS_HIGHS=ON -DHAS_CBC=ON -DHAS_IPOPT=ON ^
  -DCBC_DIR=C:/solvers/cbc ^
  -DIPOPT_DIR=C:/solvers/Ipopt-3.14.20-win64-msvs2022-md ^
  -DHAS_CPLEX=OFF -DHAS_GUROBI=OFF -DHAS_GAMS=OFF ^
  -DHAS_UNO=OFF -DHAS_PYTHON=OFF -DCOMPILE_TESTS=ON
cmake --build build-msvc-coin --parallel 4
ctest --test-dir build-msvc-coin --output-on-failure --timeout 300 -E FullInstance
build-msvc-coin\SHOT.exe test\data\alan.osil --mip=cbc --nlp=ipopt
```

These are Release packages; a Debug build needs matching Debug solver libraries.
CMake discovers the libraries directly without pkg-config and copies package
DLLs, including Ipopt's Fortran and math runtimes, beside SHOT. It also installs
those DLLs into the installation's `bin` directory. Source-built libraries can
be used through the same directory options, with their matching MSVC runtime.

#### Adding Gurobi

The native MSVC build has been tested with Gurobi 13.0.3. Point `GUROBI_DIR`
at the SDK directory containing `include`, `lib`, and `bin`, and use a valid
Gurobi license. For example, from an x64 Native Tools Command Prompt:

```bat
cmake -S . -B build-msvc-gurobi -G Ninja -DCMAKE_BUILD_TYPE=Release ^
  -DCMAKE_MSVC_RUNTIME_LIBRARY=MultiThreadedDLL ^
  -DHAS_GUROBI=ON -DGUROBI_DIR=C:/gurobi1303/win64 ^
  -DHAS_HIGHS=ON -DHAS_CBC=OFF -DHAS_IPOPT=ON ^
  -DIPOPT_DIR=C:/solvers/Ipopt-3.14.20-win64-msvs2022-md ^
  -DHAS_CPLEX=OFF -DHAS_GAMS=OFF -DHAS_UNO=OFF -DHAS_PYTHON=OFF ^
  -DCOMPILE_TESTS=ON
cmake --build build-msvc-gurobi --parallel 4
ctest --test-dir build-msvc-gurobi --output-on-failure --timeout 120 -R "^Gurobi_"
build-msvc-gurobi\SHOT.exe test\data\alan.osil --mip=gurobi --nlp=ipopt
```

The selected Gurobi C++ wrapper uses `/MD`, so select
`CMAKE_MSVC_RUNTIME_LIBRARY=MultiThreadedDLL` as shown. If also enabling Cbc,
use the `/MD` Cbc 2.10.13 package described in the wheel section; the Cbc
2.10.12 archive above requires `/MT` and cannot be combined with this wrapper.
CMake copies `gurobi130.dll` from Gurobi's `bin` directory beside SHOT in the
build directory, so SHOT, SHOTpy and the tests run from there without `PATH`
changes; Python does not search `PATH` for the DLLs of an extension module. The
DLL is not installed, so keep Gurobi's `bin` directory on `PATH` to run an
installed SHOT. Gurobi is not included in the public SHOTpy wheels.

#### Adding CONOPT

The native MSVC build has been tested with CONOPT 4.39.3. Extract
`conopt-4_39_3-win-x86_64.zip` from the [CONOPT download page](https://conopt.gams.com/download/),
for example to `C:/solvers/conopt`, and point `CONOPT_DIR` at the directory
containing `include` and `lib`:

```bat
cmake -S . -B build-msvc-conopt -G Ninja -DCMAKE_BUILD_TYPE=Release ^
  -DCMAKE_MSVC_RUNTIME_LIBRARY=MultiThreadedDLL ^
  -DHAS_CONOPT=ON -DCONOPT_DIR=C:/solvers/conopt/conopt-win-x86_64 ^
  -DHAS_HIGHS=ON -DHAS_CBC=OFF -DHAS_IPOPT=OFF ^
  -DHAS_CPLEX=OFF -DHAS_GUROBI=OFF -DHAS_GAMS=OFF -DHAS_UNO=OFF ^
  -DHAS_PYTHON=OFF -DCOMPILE_TESTS=ON
cmake --build build-msvc-conopt --parallel 4
ctest --test-dir build-msvc-conopt --output-on-failure -R "^(Conopt_|Instance_11$)"
build-msvc-conopt\SHOT.exe test\data\alan.osil --mip=highs --nlp=conopt
```

The CONOPT C++ library uses `/MD`, so select `MultiThreadedDLL` as shown (and
the `/MD` Cbc package if Cbc is also enabled). SHOT delay-loads
`conoptcpp4.dll` and `conopt4.dll`: when a CONOPT solver is created, they are
loaded from the configured SDK `lib` directory, so neither `PATH` changes nor
copies of the DLLs are needed. If the SDK has moved, SHOT falls back to the
standard DLL search, including `PATH`; if CONOPT still cannot be loaded, SHOT
warns and disables the fixed-integer NLP heuristic. CONOPT DLLs are not copied
beside SHOT or installed.

#### Building SHOTpy wheels

Windows x64 wheels are built and tested for CPython 3.11 through 3.15.
Windows ARM64, 32-bit, and free-threaded Python wheels are not currently built.

Windows x64 wheels use the bundled HiGHS and the official Cbc/Ipopt binary
packages pinned, with SHA-256 checksums, in `ThirdParty/versions.json`.
The wheel workflow downloads these through `scripts/prepare-wheel-dependencies.ps1`;
no Fortran compiler is required. SHOT and its bundled dependencies use `/MD`
to match the Cbc 2.10.13 static libraries. This differs from the Cbc 2.10.12
archive described above, which requires `/MT`.

With x64 Python installed, build and test a single wheel from an x64 Native
Tools Command Prompt (replace `cp312` with the desired supported Python version):

```bat
python -m pip install cibuildwheel==4.3.1
python -m cibuildwheel --only cp312-win_amd64 --output-dir wheelhouse
```

CMake installs SHOTSolver and the solver runtime DLLs into the Python wheel.
cibuildwheel repairs the wheel with delvewheel and runs `test/python` in an
isolated environment, including a check that NumPy can be imported first.
The GitHub wheel workflow includes Windows x64 alongside Linux and macOS.
GAMS, CPLEX, Gurobi, CONOPT, and Uno are excluded from these wheels.

#### Adding Uno

Download the Windows x64 bundle from [Uno 3.0.0](https://github.com/cvanaret/Uno/releases/tag/v3.0.0):
`Uno_binaries.v3.0.0.x86_64-w64-mingw32-cxx11.zip`. Extract it to, for example,
`C:/solvers/uno`, preserving its `bin`, `deps`, `include`, and `lib` directories.
Enable Uno in an existing MSVC build:

```bat
cmake -S . -B build-msvc-coin -DHAS_UNO=ON -DUNO_DIR=C:/solvers/uno
cmake --build build-msvc-coin --parallel 4
ctest --test-dir build-msvc-coin --output-on-failure -R "^(Uno_|EqualityConstraint_11$)"
build-msvc-coin\SHOT.exe test\data\alan.osil --mip=highs --nlp=uno
```

Although the bundle is built with MinGW, SHOT calls Uno through its C API.
CMake uses MSVC's `dumpbin` and librarian to generate an import library from
`bin/libuno.dll` in the build directory. It copies that DLL and the runtime
DLLs in `deps` beside SHOT and installs them into `bin`. No MinGW or Fortran
compiler is needed to use this bundle. The bundled GNU static libraries
cannot be linked directly into an MSVC build.

#### Adding GAMS

With GAMS installed at `C:/gams/54`, enable its interface in an existing
MSVC build (retaining that build's MIP solvers and runtime settings):

```bat
cmake -S . -B build-msvc-coin -DHAS_GAMS=ON -DGAMS_DIR=C:/gams/54
cmake --build build-msvc-coin --parallel 4
set "PATH=C:\gams\54;%PATH%"
ctest --test-dir build-msvc-coin --output-on-failure --timeout 300 -R "^GAMS_"
build-msvc-coin\SHOT.exe test\data\alan.gms --mip=highs --nlp=gams ^
  Subsolver.GAMS.NLP.Solver=ipopt
```

The build compiles the C API loaders from GAMS's `apifiles/C/api` directory.
GAMS is loaded at runtime; its directory must be on `PATH` so Windows can
resolve the dependent DLLs. Use a working GAMS license, with network access
to its license service when required. 

### Windows (MinGW-w64)

SHOT also builds with GCC from MinGW-w64, natively in MSYS2 or as a
cross-compile from Linux. The CI builds it in MSYS2's UCRT64 environment with
the bundled HiGHS and CppAD and with Cbc from MSYS2, which has no Ipopt
package. In an MSYS2 UCRT64 shell, from the SHOT source directory:

```bash
pacman -S --needed git mingw-w64-ucrt-x86_64-{gcc,cmake,ninja,pkgconf,coin-or-cbc}
cmake -S . -B build-mingw -G Ninja -DCMAKE_BUILD_TYPE=Release \
  -DCBC_DIR="$MINGW_PREFIX" -DHAS_IPOPT=OFF -DHAS_CPLEX=OFF -DHAS_GUROBI=OFF \
  -DHAS_GAMS=OFF -DSHOT_INSTALL_RUNTIME_DLLS=OFF -DCOMPILE_TESTS=ON
cmake --build build-mingw --parallel 4
ctest --test-dir build-mingw --output-on-failure --timeout 300 -E FullInstance
build-mingw/SHOT.exe test/data/alan.osil --mip=cbc
```

`SHOT_INSTALL_RUNTIME_DLLS=OFF` keeps CMake from copying every DLL in
`$MINGW_PREFIX/bin`, where Cbc's DLLs are, beside SHOT. SHOT finds them and
GCC's runtime DLLs through `PATH` in the MSYS2 shell; outside it, add the
directory, e.g., `C:\msys64\ucrt64\bin`, to `PATH`.

To cross-compile on Linux, e.g., with Fedora's MinGW-w64 packages:

```bash
sudo dnf install mingw64-gcc-c++ mingw64-winpthreads-static cmake ninja-build
mingw64-cmake -S . -B build-mingw -G Ninja -DCMAKE_BUILD_TYPE=Release \
  -DHAS_CBC=OFF -DHAS_IPOPT=OFF -DHAS_CPLEX=OFF -DHAS_GUROBI=OFF -DHAS_GAMS=OFF \
  -DCOMPILE_TESTS=ON
cmake --build build-mingw --parallel 4
```

`mingw64-cmake` builds shared libraries, so the bundled HiGHS is built as
`build-mingw/bin/libhighs.dll`. To run SHOT on Windows or under Wine, put that
DLL beside `SHOT.exe` and `libSHOTSolver.dll`, together with `libstdc++-6.dll`,
`libgcc_s_seh-1.dll` and `libwinpthread-1.dll` from
`/usr/x86_64-w64-mingw32/sys-root/mingw/bin`. Under Wine, set its graphics
driver to `null` (`wine reg add "HKCU\Software\Wine\Drivers" /v Graphics /d
null /f`); otherwise every process can wait minutes for a display.

With MinGW-w64, `libSHOTSolver.dll` exports all its symbols, as with MSVC,
since the tests and C++ programs use SHOT's internal classes as well.

### macOS (Homebrew)

```bash
brew install cbc ipopt openblas
```

CMake locates Cbc and Ipopt automatically via `pkg-config` — no
`-DCBC_DIR`/`-DIPOPT_DIR` needed once they're installed this way.

**HiGHS via Homebrew (alternative to the submodule)**: `brew install highs`
also works — Homebrew's package ships proper CMake config files, so it's
usable as an "external HiGHS" (skips compiling HiGHS from source, which is
otherwise the slowest part of a default build):

```bash
brew install highs
cmake -S . -B build -DUSE_EXTERNAL_HIGHS=on -Dhighs_DIR=/opt/homebrew/opt/highs/lib/cmake/highs
```

If Homebrew's installed version is old, run `brew upgrade highs` first —
older HiGHS releases may lack APIs `MIPSolverHighs.cpp` relies on.

**SCIP (optional)**: SHOT can also use [SCIP](https://www.scipopt.org) as MIP
solver. It is off by default; install SCIP 10 or newer, e.g., with
`brew install scip`, and enable it:

```bash
cmake -S . -B build -DHAS_SCIP=on -DSCIP_DIR=/opt/homebrew/opt/scip
```

`SCIP_DIR` is the installation directory of SCIP, or the directory of its
`scip-config.cmake`. SHOT requires SCIP 10 or newer. On Linux and Windows, the
packages of SCIP's [GitHub releases](https://github.com/scipopt/scip/releases)
can be used, e.g., `scipoptsuite_10.1.0-1+noble_amd64.deb` for Ubuntu 24.04
(`-DSCIP_DIR=/usr`) and `scipoptsuite-10.1.0-win-x64.zip` for Windows, whose
`bin` directory must then be in `PATH`. SCIP's CMake configuration in these
packages also requires the headers of GMP and MPFR, so SHOT otherwise finds
SCIP by `include/scip/scip.h` and its library in `SCIP_DIR`. The Linux library
contains Ipopt 3.14 and exports its symbols, so it cannot be used together
with another Ipopt version, e.g., Ubuntu's Ipopt 3.11, in the same build;
configure such a build with `-DHAS_IPOPT=off` or use Ipopt 3.14. It also
needs `dgemmt_` from OpenBLAS, so on Ubuntu install `libopenblas-dev`, since
`-lblas` otherwise links the reference BLAS. SCIP is then selected with `--mip=scip` or
`Dual.MIP.Solver=4`. SHOT creates the SCIP problem once and changes it between
the MIP solves; SCIP does not keep the solutions of a solve for the next one,
where they would count towards its solution limit. SCIP runs with one thread. Quadratic
objective functions and constraints, also nonconvex ones, are passed to SCIP,
which solves them to global optimality; the quadratic terms of the objective
function are given by an auxiliary variable, since SCIP's objective function
is linear.

### Proprietary solvers (GAMS, CPLEX, Gurobi)

These all require your own commercial (or free/academic) license to run,
but SHOT only needs their SDK/headers+libraries at compile time:

- **GAMS**: point CMake at the install with `-DGAMS_DIR=<path>` (default
  `/opt/gams`). No auto-detection.
- **CPLEX**: auto-detected (`cmake/FindCPLEX.cmake`) under
  `/opt/ibm/ILOG`, `/opt/IBM/ILOG`, `$HOME/Applications/IBM/ILOG`, and
  `$HOME/Applications` (this is how a Mac install under
  `~/Applications/CPLEX_Studio<version>` gets found); override with
  `-DCPLEX_DIR=<path>/cplex` if installed elsewhere.
- **Gurobi 10.0 or newer**: auto-detected (`cmake/FindGUROBI.cmake`) under
  `/opt/gurobi*/linux64` (Linux) or `/Library/gurobi*/mac64`,
  `/Library/gurobi*/macos_universal2`, `/Library/gurobi*/macos_arm64`
  (macOS) — these are Gurobi's own standard installer locations. With several
  versions installed, the newest is used; override with `-DGUROBI_DIR=<path>`
  to use another version or one installed elsewhere. For a Windows MSVC build,
  see “Adding Gurobi” above.

If you don't have one of these, just turn it off explicitly (see below) —
don't leave it on `ON` (the default) and hope it's silently skipped, since
a partial/broken install can still be *found* but fail later in the build.

### SHOTpy with proprietary solvers

Public wheels do not include the CPLEX, Gurobi, GAMS, or CONOPT SDKs. If one of
these products is installed and licensed locally, force an sdist build and pass
its existing SHOT CMake options through pip. For example:

```bash
python -m pip install SHOTpy --no-binary SHOTpy --no-cache-dir --force-reinstall \
    --config-settings=cmake.define.HAS_GUROBI=on \
    --config-settings=cmake.define.GUROBI_DIR=/opt/gurobi1303/linux64
```

Use the same pattern with `HAS_CPLEX`/`CPLEX_DIR` or `HAS_GAMS`/`GAMS_DIR`.
`CPLEX_DIR` can point to the CPLEX Studio installation root or its `cplex`
subdirectory. `GAMS_DIR` must contain `apifiles` and the GAMS executable
(on macOS, use the framework's versioned `Resources` directory).
Multiple integrations can be enabled in the same build by passing each pair
of settings.

Replace `GUROBI_DIR` with your local installation path. Verify the resulting
build with `python -c "import SHOTpy; print(SHOTpy.HAS_GUROBI)"`; it should print
`True`. The `SHOT` command installed by this build has the same solvers, e.g.,
`SHOT problem.nl --mip=gurobi`.

For CONOPT on Linux, macOS, or Windows x64, download and extract the
[CONOPT C++ SDK](https://conopt.gams.com/download/), then rebuild from this
checkout (which includes the CONOPT integration):

```bash
python -m pip install . --no-cache-dir --force-reinstall \
    --config-settings=cmake.define.HAS_CONOPT=on \
    --config-settings=cmake.define.CONOPT_DIR=/absolute/path/to/conopt-sdk
python -c "import SHOTpy; assert SHOTpy.HAS_CONOPT"
```

`CONOPT_DIR` must contain `include/conopt.hpp` and the SDK's `lib` directory.
Once a release containing this integration is available on PyPI, the same
options can be passed to `pip install SHOTpy --no-binary SHOTpy` as above.
Select CONOPT in Python with:

```python
solver.updateSetting(
    "Primal.FixedInteger.Solver", int(SHOTpy.PrimalNLPSolver.Conopt)
)
```

This builds a local wheel linked to your external SDK. Keep the SDK at its
configured location; CONOPT libraries are not installed into the wheel by this
build. Do not run wheel repair tools (`auditwheel`, `delocate`, or `delvewheel`)
on this local wheel, since they can copy external libraries into it. On Windows,
build from an x64 Native Tools Command Prompt with the `CBC_DIR`, `IPOPT_DIR`,
and `CMAKE_ARGS=-DCMAKE_MSVC_RUNTIME_LIBRARY=MultiThreadedDLL` settings used
for the [Windows wheels](#building-shotpy-wheels);
SHOTpy then loads CONOPT from the configured SDK, without `PATH` changes. The public
wheel build keeps CONOPT disabled. See the
[CONOPT instructions](#conopt-primal-nlp-solver)
for licensing, demo limits, and solver settings.

The compiler toolchain and open-source dependencies described in this guide
are still required for a source build.

## Configuring with CMake

SHOT requires standard C++17, with compiler extensions disabled. All SHOT C++
targets (including tests and Python bindings) use `-Wall -Wextra -Wpedantic
-pedantic-errors -Wformat=2 -Wimplicit-fallthrough` on GCC/Clang, or `/W4
/permissive- /Zc:__cplusplus` on MSVC. Third-party targets do not inherit these
warning flags.

For a strict development build, using the solver options appropriate to your installation:

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Debug -DCOMPILE_TESTS=ON \
  -DSHOT_WARNINGS_AS_ERRORS=ON -Werror=dev -Werror=deprecated
cmake --build build --parallel
ctest --test-dir build --output-on-failure --timeout 300 -E FullInstance
```

`SHOT_WARNINGS_AS_ERRORS` defaults to `OFF`; enabling it makes SHOT compiler
warnings fatal. C++ standard violations diagnosed by `-pedantic-errors` are
fatal regardless. The CMake `-Werror` switches separately make developer and
deprecation warnings fatal during configuration.

For a broader GCC/Clang audit, add `-DSHOT_EXTRA_WARNINGS=ON` to enable
`-Wconversion -Wsign-conversion -Wshadow -Wnon-virtual-dtor -Woverloaded-virtual`.
This optional mode may produce substantial diagnostics in existing code; use
`-DSHOT_WARNINGS_AS_ERRORS=OFF` to collect them all before addressing them.

With MSVC, SHOT is compiled with `/W4`, which already includes conversion and
shadowing warnings; the CI builds it with `SHOT_WARNINGS_AS_ERRORS=ON`. Four
warnings are disabled: C4251 and C4275 (standard library types in the DLL
interface, so users of `SHOTSolver.dll` need the same compiler and runtime),
C4250 (inheritance via dominance, used on purpose by the NLP solvers) and C4661
(a member that CppAD declares without defining).

There is no portable "all relevant warnings" switch, and a successful build
checks only the enabled backends and code paths. Validate both Debug and Release
with GCC and Clang when changing portability-sensitive code.


Key options (all `option(...)` declarations live at the top of the root
`CMakeLists.txt`):

| Option | Default | Meaning |
| --- | --- | --- |
| `HAS_CBC` | `ON` | Cbc MIP solver |
| `HAS_CPLEX` | `ON` | CPLEX MIP solver |
| `HAS_GUROBI` | `ON` | Gurobi MIP solver |
| `HAS_HIGHS` | `ON` | HiGHS MIP solver — like the others, optional; turn off with `-DHAS_HIGHS=off` (see “Getting the source” re: `USE_EXTERNAL_HIGHS`) |
| `HAS_SCIP` | `OFF` | SCIP MIP solver (see “macOS (Homebrew)”), found by `SCIP_DIR` |
| `HAS_IPOPT` | `ON` | Ipopt NLP solver |
| `HAS_UNO` | `OFF` | Uno NLP solver (see “Installing dependencies”) — off by default because building Uno needs a Fortran compiler |
| `HAS_GAMS` | `ON` | GAMS interface (modeling system + NLP solver) |
| `HAS_AMPL` | `ON` | AMPL MP `.nl` file interface |
| `HAS_CONOPT` | `OFF` | CONOPT NLP solver (see “CONOPT primal NLP solver”) |
| `USE_EXTERNAL_HIGHS` | `OFF` | Use a pre-built HiGHS (found via `highs_DIR` or the default CMake search paths) instead of the submodule |
| `USE_EXTERNAL_CPPAD` | `OFF` | Use an installed CppAD, version 20260000 or later, searched first in `CPPAD_ROOT`, instead of building the submodule (see “Getting the source”) |
| `HAS_PYTHON` | `OFF` | Build the `SHOTpy` Python bindings (needs Python3 dev headers; pybind11 comes from the submodule) |
| `SHOT_WARNINGS_AS_ERRORS` | `OFF` | Treat SHOT C++ warnings as errors |
| `SHOT_EXTRA_WARNINGS` | `OFF` | Additional GCC/Clang conversion, shadowing, and virtual-function diagnostics |
| `COMPILE_TESTS` | `OFF` | Build the `test_runner` test suite (“Running the tests”) |
| `GENERATE_EXE` | `ON` | Build the `./SHOT` console executable |
| `SHOT_INSTALL_RUNTIME_DLLS` | `ON` | On Windows, copy the DLLs of Cbc, Ipopt and Uno beside SHOT in the build directory and install them; turn off when they come from a shared prefix such as MSYS2 (see “Windows (MinGW-w64)”) |
| `SHOT_PRECOMPILE_HEADERS` | `ON` | Precompile the third-party and standard headers that most SHOT files include, to speed up compilation; ignored with MSVC |
| `SIMPLE_OUTPUT_CHARS` | `OFF` | Use only ASCII characters in the console output (always on for MSVC and MinGW) |

`<SOLVER>_DIR` cache variables (`CBC_DIR`, `CPLEX_DIR`, `GUROBI_DIR`,
`IPOPT_DIR`, `GAMS_DIR`, `CONOPT_DIR`, `UNO_DIR`, `SCIP_DIR`) override where each
dependency is searched for, as described in “Installing dependencies”, `highs_DIR`
where an external HiGHS is searched for, and
`CPPAD_ROOT` where an external CppAD is searched for.

Also set `-DCMAKE_BUILD_TYPE=<Release|Debug|RelWithDebInfo>` explicitly —
it isn't set by default. Note that leaving it unset still disables
assertions (`-DNDEBUG` is added whenever `CMAKE_BUILD_TYPE` is not
`Debug`, and an *unset* build type is "not Debug" too), but you also won't
get `-O2`-style optimization flags either way, so an unset build type is
the worst of both — always pass it explicitly.

Minimal open-source-only build (Cbc + Ipopt + HiGHS, no proprietary
solvers):

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DHAS_GAMS=off -DHAS_CPLEX=off -DHAS_GUROBI=off
```

Matching CI's Linux configure (Cbc/Ipopt built via coinbrew into
`ThirdParty/`, tests on, GAMS/Gurobi/CPLEX off):

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release \
  -DHAS_CBC=on -DCBC_DIR=ThirdParty/Cbc \
  -DHAS_IPOPT=on -DIPOPT_DIR=ThirdParty/Ipopt \
  -DHAS_GAMS=off -DHAS_GUROBI=off -DHAS_CPLEX=off \
  -DCOMPILE_TESTS=on
```

## Building

```bash
cmake --build build -j<N>
```

(or `cd build && make -j<N>` for the default Unix Makefiles generator).
This produces the `./SHOT` console executable and `libSHOTSolver` inside
`build/` (plus `SHOTpy` if `HAS_PYTHON=on`). A full build including
compiling HiGHS from source (`HAS_HIGHS=on`, the default) can take several
minutes; pass `-DHAS_HIGHS=off` at configure time if you don't need it and
want a faster build.

To speed up rebuilds, install [ccache](https://ccache.dev); CMake uses it
when it is found, unless `CMAKE_<LANG>_COMPILER_LAUNCHER` is set. Most of the
compile time of a SHOT file is spent on the headers of Eigen, CppAD and
spdlog, so these and some standard headers are precompiled
(`SHOT_PRECOMPILE_HEADERS`), except with MSVC. If several build directories or worktrees share
one cache, raise its size (`ccache -M 20G`) and set `base_dir` to a directory
that contains them all (`ccache -o base_dir=$HOME`), so that their files
also hit the cache of the others.

If `pybind11-stubgen` is installed in the Python that CMake finds
(`pip install pybind11-stubgen`), the build also generates the type stubs
`SHOTpy.pyi` next to the module, so that editors and type checkers know the
classes, signatures and docstrings of `SHOTpy`. A signature that cannot be
written as a Python type, e.g., one that shows a C++ type name, then fails
the build.

## Installing SHOT

After building, install to a writable prefix:

```bash
cmake --install build --prefix "$HOME/.local"
"$HOME/.local/bin/SHOT" --help
```

The command-line program is installed in `bin`, while `libSHOTSolver` and the
CppAD library built with SHOT are installed in the platform's CMake library
directory (usually `lib` or `lib64`). A HiGHS library built
from the bundled submodule is installed there too. Dependencies supplied
externally, such as Ipopt, Cbc, CPLEX, Gurobi, GAMS, or an external HiGHS,
must remain available on the target system. `-DGENERATE_EXE=off` installs the
library without the command-line program. When `HAS_PYTHON=on`, use
`--component Runtime` followed by `--component Development` to install only
the native command-line program and C++ package; the Python component remains
separate.

The installation also contains a CMake package for C++ applications. In a
separate project's `CMakeLists.txt`:

```cmake
find_package(SHOT 2.0 CONFIG REQUIRED)
add_executable(my_solver main.cpp)
target_link_libraries(my_solver PRIVATE SHOT::SHOTSolver)
```

Configure that project with `-DCMAKE_PREFIX_PATH="$HOME/.local"` if the
prefix is not in CMake's default search paths. The imported target supplies
SHOT's include directories and C++17 requirement. The headers are installed in
`include/SHOT`; include them as, e.g., `#include <SHOT/Solver.h>`. Public
headers that expose CppAD, Eigen, spdlog, Boost, MC++, or tinyxml2 use the
matching bundled headers installed with SHOT. Code that includes an optional
solver's own headers still needs that solver's development package.

A SHOT built with `USE_EXTERNAL_CPPAD=on` installs neither CppAD's headers
nor its library. Its CMake package then finds the CppAD that SHOT was built
with, in the same version, in that CppAD's prefix unless `CPPAD_ROOT` is set,
and the imported target links it. The installed program and library find
`cppad_lib` where it is installed, so keep that installation on the target
system.

## Running the tests

Tests must be enabled at configure time, i.e. add `-DCOMPILE_TESTS=on` to
whichever `cmake` configure command from “Configuring with CMake” you used, then rebuild
and run from the build directory:

```bash
cmake --build build -j<N>
cd build
ctest --output-on-failure
```

This is genuinely useful when debugging, not just for CI: individual test
cases can be run directly (`./test/test_runner <Name>test <part>`), and
`InstanceTest` solves a batch of real problem instances against known
expected objectives — a fast way to check whether a change regressed
solver behavior. For the full breakdown of test structure, how to run a
single failing test in isolation, and how to use `InstanceTest` results to
drive a `--debug` investigation, see
[Automated tests as a debugging aid](DeveloperDebugging.md#automated-tests-as-a-debugging-aid).

## CONOPT primal NLP solver

CONOPT is an optional commercial NLP backend for fixed-integer subproblems from
AMPL, OSiL, GAMS, and API models. Download
and extract the [CONOPT SDK](https://conopt.gams.com/download/) for your platform.
The 4.39.2 SDK provides `include/conopt.hpp`, `libconoptcpp`, and `libconopt`.
The compiled C++ wrapper is used directly; Ipopt is not required by this backend.

```sh
cmake -S . -B build -DHAS_CONOPT=ON -DCONOPT_DIR=/path/to/conopt-sdk
cmake --build build -j
./build/SHOT problem.nl --nlp=conopt
```

`HAS_CONOPT` defaults to `OFF`. If requested but the SDK is not found, CMake warns
and disables it. Keep the SDK's `lib` directory, including its bundled runtime
libraries, available at runtime. The SDK library directory is included in build
and install rpaths; binaries do not bundle or redistribute CONOPT. For Windows,
see [Adding CONOPT](#adding-conopt) in the MSVC instructions.

On Linux, install into a chosen prefix with `cmake --install build --prefix /path/to/prefix`.
The executable in `bin` finds SHOT and its built CppAD runtime in the prefix's
`lib` directory. External solver SDKs must remain at their configured locations.
When `HAS_PYTHON=ON`, the installation also includes `lib/SHOTpy*.so`; add that
directory to `PYTHONPATH` to import the installed module. No `LD_LIBRARY_PATH`
setting is needed for these installed targets.

For a full license, set all four environment variables before starting SHOT:
`CONOPT_LICENSE_INT_1`, `CONOPT_LICENSE_INT_2`, `CONOPT_LICENSE_INT_3`, and
`CONOPT_LICENSE_TEXT`. SHOT does not persist license values in model or option files.
When SHOT is run as a GAMS solver from the GAMS distribution, it uses the GAMS/CONOPT
license instead, if there is one, and otherwise the environment variables.
With no license configuration, CONOPT uses demo mode. Incomplete configuration
produces a warning. See [CONOPT licensing](https://conopt.gams.com/licensing/)
for demo and academic eligibility and usage terms. The NLP demo limit is 1000
variables and 1000 rows, counting generated ranged-constraint slacks and the
objective row (a constant objective also uses a fixed auxiliary column). A license or size failure skips that primal NLP attempt; it does
not switch the running heuristic to another backend.

CONOPT uses `Primal.FixedInteger.IterationLimit` and
`Primal.FixedInteger.TimeLimit`. As for Ipopt, bounds with an absolute value of
at least 1e20, including the artificial bounds SHOT gives unbounded variables,
are infinite. `Subsolver.Conopt.FeasibilityTolerance` (Rtnwma)
and `Subsolver.Conopt.OptimalityTolerance` (Rtredg) default to `1e-9`.
`Subsolver.Conopt.DerivativeCheck` makes CONOPT compare the first and second
derivatives with numerical ones (Lkdebg, Lkdeb2), at the initial point (`-1`)
or every n-th iteration (`n`); CONOPT stops with an error if they differ. The
CONOPT tests run with it. Solutions
are checked against SHOT's bounds and linear/nonlinear feasibility tolerances
before submission, including feasible solutions at an iteration or time limit.
Logging honors `Output.Console.PrimalSolver.Show`. Callback evaluations run
serially. Debug output includes the source model/current bounds and CONOPT
option values.

The adapter retains the finalized model structure between fixed-integer NLP
solves, refreshing bounds and starting values for each solve. Quadratic Hessians
are reused, linear rows are skipped in Hessian evaluation, and nonlinear
constraint derivatives are batched where CONOPT's evaluation requests permit it.
A Jacobian entry is nonlinear only if its variable is in the Hessian sparsity
pattern of the row; all other entries, also in rows with a nonlinear
expression, are passed to CONOPT as constants.
The source model must remain structurally unchanged for the lifetime of its
`NLPSolverConopt` instance; create a new instance after changing its structure.

Enable `COMPILE_TESTS` and run `ctest --test-dir build -R '^Conopt_' --output-on-failure` for the backend tests. `Instance_11` uses HiGHS with CONOPT
when both are enabled; larger instance collections may exceed demo limits.

## Next steps

- Running the compiled solver: [docs/CommandLineUsage.md](CommandLineUsage.md).
- Debugging solver behavior: [docs/DebuggingSHOT.md](DebuggingSHOT.md).

#!/usr/bin/env bash
# Set up everything this checkout needs, inside the checkout. See SETUP.md.
#
#   ./setup.sh [PART...]            fetch, build and install what is missing or stale
#   ./setup.sh --check [PART...]    only report; exit 1 if anything is missing or stale
#
# PART (default: all of them):
#   msl        third_party/msl: Modelica Standard Library 4.0.0 (git submodule)
#   rumoca     third_party/rumoca: Rumoca, branch rumoca-bitcode-v1 (git submodule),
#              built to third_party/rumoca/target/release/rumoca
#   compose    tools/fire-compose: its crates (pinned by Cargo.lock) fetched, so
#              the documented `cargo ... --offline` commands work, and built
#   ardupilot  third_party/ardupilot (git submodule; runtime/hosts/ardupilot/build.sh
#              builds it and patches its working tree)
#   world      third_party/world: the FMI runtime of the tools/fmi harnesses (git
#              submodule), built to third_party/world/build
#   venv       build/venv: the Python packages of requirements.txt (with
#              third_party/inception, the differential tester, a git submodule)
#
# Idempotent: when everything is in place a run changes nothing and takes a few
# seconds. Every version is pinned by this repository (the submodule commits,
# requirements.txt, third_party/rumoca/rust-toolchain.toml). What it cannot
# provide, the system packages, it checks and names (SETUP.md, "Prerequisites").
set -euo pipefail
root=$(cd "$(dirname "$0")" && pwd)
cd "$root"

check=
parts=()
for a in "$@"; do
  case $a in
    --check) check=1 ;;
    msl|rumoca|compose|ardupilot|world|venv) parts+=("$a") ;;
    -h|--help) sed -n '2,25p' "$0" | sed 's/^# \{0,1\}//'; exit 0 ;;
    *) echo "setup.sh: unknown argument $a (see ./setup.sh --help)" >&2; exit 2 ;;
  esac
done
((${#parts[@]})) || parts=(msl rumoca compose ardupilot world venv)
want() { [[ " ${parts[*]} " == *" $1 "* ]]; }

problems=0
ok()   { printf '  ok       %s\n' "$*"; }
bad()  { printf '  MISSING  %s\n' "$*"; problems=$((problems + 1)); }
warn() { printf '  WARNING  %s\n' "$*"; }
step() { printf '== %s\n' "$*"; }

# --- System prerequisites: the only things not in the repository. -----------
step "system prerequisites"
need() {  # need COMMAND WHAT-PROVIDES-IT
  if command -v "$1" > /dev/null; then ok "$1 ($(command -v "$1"))"; else bad "$1: install $2"; fi
}
need git "git"
need python3 "python3 (3.11 or newer)"
need gcc "build-essential"
need g++ "build-essential"
need make "build-essential"
need cmake "cmake"
need rustup "rustup (https://rustup.rs): the pinned Rust toolchains are installed through it"
need cargo "rustup (https://rustup.rs)"
if command -v python3 > /dev/null; then
  if python3 -c 'import sys; sys.exit(sys.version_info < (3, 11))'; then
    ok "python3 $(python3 -c 'import platform; print(platform.python_version())')"
  else
    bad "python3 is $(python3 -c 'import platform; print(platform.python_version())'); 3.11 or newer is needed (tomllib)"
  fi
  python3 -c 'import ensurepip, venv' 2> /dev/null && ok "python3 venv module" ||
    bad "the python3 venv module: install python3-venv"
  if python3 -c 'import wx' 2> /dev/null; then ok "wxPython (the MAVProxy map)"
  else warn "no wxPython: MAVProxy runs without its map (install python3-wxgtk4.0)"; fi
fi
if command -v omc > /dev/null; then ok "omc ($(omc --version 2> /dev/null | head -1); optional)"
else warn "no omc: the OpenModelica cross-checks and probes are skipped (optional; SETUP.md)"; fi
# A C compiler earlier on PATH than the system's (for example a research clang
# in ~/bin) must not be picked up: the builds use CC=gcc CXX=g++ unless set.
for c in clang clang++ cc c++; do
  p=$(command -v "$c" 2> /dev/null) || continue
  case $p in /usr/bin/*|/usr/lib/ccache/*|/usr/local/bin/*|/bin/*) ;;
    *) warn "$c on PATH is $p (not the system's). The builds here use CC=${CC:-gcc} CXX=${CXX:-g++}; keep it that way." ;;
  esac
done
if ((problems)); then
  echo "setup.sh: install the system packages above, then run ./setup.sh again (SETUP.md)." >&2
  exit 1
fi

# --- Settings that replace what this script provides. -----------------------
# tools/fmi/local.env or the environment can point a tool elsewhere; say so, so
# that a stale setting is not silently preferred to the pinned copy.
for v in MODELICA_LIBS RUMOCA WORLD_ROOT; do
  from=
  if [[ -n ${!v:-} ]]; then from="the environment: ${!v}"
  elif [[ -f tools/fmi/local.env ]] && grep -Eq "^[[:space:]]*$v[[:space:]]*\??=" tools/fmi/local.env; then
    from="tools/fmi/local.env: $(grep -E "^[[:space:]]*$v[[:space:]]*\??=" tools/fmi/local.env | tail -1 | cut -d= -f2- | xargs)"
  fi
  [[ -z $from ]] || warn "$v is set in $from; it replaces the pinned copy under third_party/"
done

# --- Submodules at their pinned commits. -------------------------------------
submodule() {  # submodule PATH
  local s; s=$(git submodule status -- "$1" 2> /dev/null | cut -c1)
  case $s in
    " ") ok "$1 at $(git -C "$1" rev-parse --short HEAD)"; return ;;
    "-") [[ -n $check ]] && { bad "$1 not checked out"; return; } ;;
    "+") [[ -n $check ]] && { bad "$1 is not at its pinned commit ($(git -C "$1" rev-parse --short HEAD))"; return; } ;;
    *)   bad "$1: git submodule status says '$s' (merge conflict?)"; return ;;
  esac
  git submodule update --init -- "$1"
  ok "$1 at $(git -C "$1" rev-parse --short HEAD)"
}
step "submodules"
want msl && submodule third_party/msl
want rumoca && submodule third_party/rumoca
want ardupilot && submodule third_party/ardupilot
want world && submodule third_party/world
want venv && submodule third_party/inception
if want msl && [[ -e third_party/msl/.git ]] && ! [[ -f third_party/msl/Complex.mo && -d third_party/msl/Modelica ]]; then
  bad "third_party/msl has no Modelica/ and Complex.mo"
fi

# --- Rumoca: built from its submodule, rebuilt when the pin moves. ----------
if want rumoca && [[ -f third_party/rumoca/Cargo.toml ]]; then
  step "rumoca"
  bin=third_party/rumoca/target/release/rumoca stamp=third_party/rumoca/target/release/rumoca.commit
  head=$(git -C third_party/rumoca rev-parse HEAD)
  if [[ -x $bin && -f $stamp && $(cat "$stamp") == "$head" ]]; then
    ok "$bin ($("$bin" --version 2>&1 | head -1), ${head:0:8})"
  elif [[ -n $check ]]; then
    bad "$bin is missing or not built from the pinned commit ${head:0:8}"
  else
    echo "  building Rumoca ${head:0:8} (several minutes the first time)"
    # The toolchain pinned by its rust-toolchain.toml: rustup >= 1.28 installs
    # it here; older rustup installs it on the first cargo call below.
    (cd third_party/rumoca && { rustup toolchain install > /dev/null 2>&1 || true; } &&
       cargo build --release --locked -p rumoca --bin rumoca)
    echo "$head" > "$stamp"
    ok "$bin ($("$bin" --version 2>&1 | head -1))"
  fi
fi

# --- fire-compose: crates from Cargo.lock, then the debug build `cargo run` uses.
if want compose; then
  step "fire-compose"
  manifest=tools/fire-compose/Cargo.toml
  # This machine's target only: a plain fetch also wants other platforms' crates.
  host=$(rustc -vV | sed -n 's/^host: //p')
  if cargo fetch --offline --locked --target "$host" --manifest-path "$manifest" > /dev/null 2>&1 &&
     [[ -x tools/fire-compose/target/debug/fire-compose ]]; then
    ok "tools/fire-compose (crates fetched, built)"
  elif [[ -n $check ]]; then
    bad "tools/fire-compose: crates not fetched or not built"
  else
    cargo fetch --locked --target "$host" --manifest-path "$manifest" > /dev/null
    cargo build -q --locked --manifest-path "$manifest"
    ok "tools/fire-compose (crates fetched, built)"
  fi
fi

# --- world: the FMI runtime library the tools/fmi harnesses link. -----------
if want world && [[ -f third_party/world/CMakeLists.txt ]]; then
  step "world"
  lib=third_party/world/build/libworld_model.so stamp=third_party/world/build/world.commit
  head=$(git -C third_party/world rev-parse HEAD)
  if [[ -f $lib && -f $stamp && $(cat "$stamp") == "$head" ]]; then
    ok "$lib (${head:0:8})"
  elif [[ -n $check ]]; then
    bad "$lib is missing or not built from the pinned commit ${head:0:8}"
  else
    # No build type, as world's README builds it: its -Werror and the -O2
    # fortify warnings of a Release build do not go together.
    cmake -S third_party/world -B third_party/world/build -DWM_BUILD_TESTS=OFF \
      -DCMAKE_C_COMPILER="${CC:-gcc}" > /dev/null
    cmake --build third_party/world/build --target world_model -j > /dev/null
    echo "$head" > "$stamp"
    ok "$lib"
  fi
fi

# --- build/venv: requirements.txt, reinstalled when it changes. -------------
if want venv; then
  step "python venv"
  venv=build/venv
  sum=$( { sha256sum requirements.txt; python3 -c 'import sys; print(sys.version)'; } | sha256sum | cut -c1-16)
  if [[ -x $venv/bin/python && -f $venv/.requirements && $(cat "$venv/.requirements") == "$sum" ]]; then
    ok "$venv (requirements.txt installed)"
  elif [[ -n $check ]]; then
    bad "$venv is missing or does not match requirements.txt"
  else
    [[ -x $venv/bin/python ]] || python3 -m venv --system-site-packages "$venv"
    "$venv/bin/python" -m pip install -q --upgrade pip
    # PYTHONWARNINGS: setuptools build-backend warnings (inception's packaging), not errors.
    PYTHONWARNINGS=ignore "$venv/bin/python" -m pip install -q -r requirements.txt
    echo "$sum" > "$venv/.requirements"
    ok "$venv (requirements.txt installed)"
  fi
fi

if ((problems)); then
  [[ -n $check ]] && echo "setup.sh: run ./setup.sh to fix the above (SETUP.md)." >&2
  exit 1
fi
step "set up${check:+ (checked)}"

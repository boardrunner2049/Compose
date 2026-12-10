# Setup

Everything this repository needs is pinned in it and set up inside the
checkout by one script. Nothing is read from your home directory, from a
sibling checkout or from whatever happens to be on `PATH`.

```sh
git clone https://github.com/boardrunner2049/ModelicaCPSLibrary.git
cd ModelicaCPSLibrary
./setup.sh            # fetch, build and install what is missing (idempotent)
./setup.sh --check    # report only; exits 1 if anything is missing or stale
```

The first run takes a while: about 4 minutes to build Rumoca, plus the
downloads (the pinned Rust nightly, the submodules and the Python packages).
After that, a run takes about a second and changes nothing. You don't
normally need to run it by hand: `runtime/hosts/ardupilot/build.sh` (and so
`run.sh` and the Compose page's **Build & fly**) runs the parts it needs
first.

## Prerequisites

These are the only things `setup.sh` cannot provide. It checks each one and
names the package when one is missing.

| Need | Ubuntu package | Why |
|---|---|---|
| git | `git` | submodules |
| Python 3.11 or newer, with `venv` | `python3`, `python3-venv` | every script; `tomllib` |
| gcc, g++, make | `build-essential` | ArduPilot SITL, the vehicle runtime, `world`, FMUs |
| CMake | `cmake` | the vehicle runtime, `world` |
| rustup (and its cargo) | from <https://rustup.rs> | Rumoca's pinned nightly and fire-compose; install rustup itself, not a distribution's `cargo` |
| wxPython (optional) | `python3-wxgtk4.0` | the MAVProxy map; without it MAVProxy runs with no map |
| OpenModelica (optional) | `openmodelica`, from <https://openmodelica.org> | only the cross-checks and probes that compare against `omc` (`FIRE_TEST_OMC=1`, `tools/probe_*.py`, `cp_calibration crosscheck`); building and flying do not need it |

On Ubuntu 24.04:

```sh
sudo apt install git python3 python3-venv build-essential cmake python3-wxgtk4.0
curl --proto '=https' --tlsv1.2 -sSf https://sh.rustup.rs | sh
```

The setup has been tested on Ubuntu 24.04 with Python 3.12.

## What is pinned, and where it ends up

| Dependency | Pinned by | Set up at | Used by |
|---|---|---|---|
| Modelica Standard Library 4.0.0 (`package.mo` declares `uses(Modelica(version="4.0.0"))`) | submodule `third_party/msl`, tag `v4.0.0` (`6626538a`) | `third_party/msl` (`Modelica/`, `ModelicaServices/`, `Complex.mo`) | every FMU export (`tools/fmi/tools/fire_compile.py`) |
| Rumoca, fork `Arslan8/rumoca`, branch `rumoca-bitcode-v1` | submodule `third_party/rumoca` at `7b5f9ffc`; its toolchain by its `rust-toolchain.toml` (`nightly-2026-02-27`); its crates by its `Cargo.lock` | `third_party/rumoca/target/release/rumoca` | every FMU export, the calibration pipelines |
| fire-compose's crates | `tools/fire-compose/Cargo.lock` | the cargo registry (`cargo fetch`) and `tools/fire-compose/target/debug` | the composer, Compose, `build.sh` |
| ArduPilot | submodule `third_party/ardupilot` at `1ebd4d99` | built by `runtime/hosts/ardupilot/build.sh` into `third_party/ardupilot/build/sitl` | SITL |
| world (FMI 3 runtime) | submodule `third_party/world` at `4b0aab8c` | `third_party/world/build/libworld_model.so` | the `tools/fmi` harnesses |
| inception (differential tester) | submodule `third_party/inception` at `3810ef8c` | installed into `build/venv` (editable) | `tools/difftest` |
| Python packages | `requirements.txt` (exact versions) | `build/venv` | `build.sh`/`run.sh` (ArduPilot's waf, MAVProxy, the mission checks), Compose, the calibration pipelines, the `tools/fmi` harness tools, difftest |

`build/venv` is created with `--system-site-packages` for one reason:
wxPython, which pip cannot install on Linux without compiling it. Every other
package the code imports is pinned in `requirements.txt` and installed into
the venv, so the venv's copies take precedence over the system's. numpy and
scipy are pinned together for this reason: a venv numpy 2 next to a system
scipy built for numpy 1 breaks `import scipy`.

`setup.sh` records what it built: `third_party/rumoca/target/release/rumoca.commit`,
`third_party/world/build/world.commit` and `build/venv/.requirements` (a hash
of `requirements.txt` and the Python version). When a pin moves, the next run
rebuilds or reinstalls that part.

## How the tools find them

Each tool defaults to the pinned copy, and it stops with a message naming
`./setup.sh` if that copy is missing. None of them falls back to an unpinned
copy, because an unpinned compiler builds different FMUs.

| Setting | Default | Read by |
|---|---|---|
| `MODELICA_LIBS` | `third_party/msl` | `tools/fmi/tools/fire_compile.py` (and so `make_fmu.py`, `build_vehicle_fmu.py`, the harnesses) |
| `RUMOCA` | `third_party/rumoca/target/release/rumoca` | `fire_compile.py`, `tools/calibration/cp_calibration/fmu.py` |
| `WORLD_ROOT` | `third_party/world` | `tools/fmi/harness.mk`, `tools/fmi/vehicle/Makefile` |
| `PYTHON` | `build/venv/bin/python` | `tools/fmi/harness.mk`, `tools/fmi/vehicle/Makefile` |
| `MAVPROXY` | `build/venv/bin/mavproxy.py` | `runtime/hosts/ardupilot/run.sh` |
| `CC`, `CXX` | `gcc`, `g++` | `runtime/hosts/ardupilot/build.sh` (ArduPilot, the runtime), `setup.sh` (world) |

To try a different copy of one (a Rumoca branch under development, say), set
the variable in the environment or in `tools/fmi/local.env` (see
`tools/fmi/local.env.example`). `./setup.sh` prints a warning for every such
setting, so a forgotten one cannot quietly replace the pinned copy.

## Changing a pin

Change the pin, run `./setup.sh`, and commit both the pin and the documents
that mention its version (this file and, for Rumoca,
`docs/vehicle-interface.md` §1).

```sh
# A submodule (msl, rumoca, world, inception; ardupilot likewise):
git -C third_party/rumoca fetch --depth 1 origin <commit>
git -C third_party/rumoca checkout <commit>
git add third_party/rumoca
./setup.sh                      # rebuilds Rumoca: the recorded commit differs

# A Python package: edit its line in requirements.txt, then
./setup.sh                      # reinstalls: requirements.txt changed
```

A new Rumoca changes every FMU: `build_vehicle_fmu.py --if-changed` keys on
the compiler's hash and recompiles them.

## Adding a dependency

Every new outside tool, library or package goes in through the same door, in
the same change that starts using it:

1. Pin it in the repository: a submodule under `third_party/` (at a commit,
   shallow where it is large) or an exact version in `requirements.txt`.
2. Make `setup.sh` provide it, and make `setup.sh --check` detect when it is
   missing or stale.
3. Make the code default to the pinned copy, inside the checkout. Never
   default to a path outside it (`$HOME/...`, `/data/...`, a binary on
   `PATH`).
4. Add it to the tables above.

If it cannot be pinned (a system package), add it to `setup.sh`'s
prerequisite checks and to the Prerequisites table.

## Troubleshooting

| Message | Cause, fix |
|---|---|
| `MODELICA_LIBS is not set` | From before the MSL was pinned. Update the checkout and run `./setup.sh`. |
| `no Modelica Standard Library at .../third_party/msl` | The submodule is not checked out: `./setup.sh`. |
| `no Rumoca at .../third_party/rumoca/target/release/rumoca` | Not built yet: `./setup.sh`. If `RUMOCA` is set, it names a missing file. |
| `no .../build/venv/bin/python` or `no MAVProxy at ...` | `./setup.sh`. |
| `build failed; run .../build.sh FILE to see why` (from `run.sh` or Compose) | Run that command: it shows the whole build. Then `./setup.sh --check`. |
| `WARNING clang on PATH is ~/bin/clang` | Another clang shadows the system's. The builds here use `CC=gcc CXX=g++`, so this is harmless unless you set `CC`/`CXX` to it. (ArduPilot SITL built with clang loses networking.) |
| `WARNING MODELICA_LIBS is set in ...` (or `RUMOCA`, `WORLD_ROOT`) | That setting replaces the pinned copy. Remove it unless you mean it. |
| `ImportError: numpy.core.multiarray failed to import` | A numpy in the venv that does not match a scipy from the system. Keep numpy and scipy pinned together in `requirements.txt`, then `./setup.sh`. |
| world: `ignoring return value of 'system'` with `-Werror` | world built as a Release build. `setup.sh` builds it with no build type, as world's README does. |
| `cargo ... --offline` fails to download a crate | The crates are not fetched yet: `./setup.sh compose`. |

## Known gap

OpenModelica's scripts (`loadModel(Modelica, {"4.0.0"})`) load the MSL that
OpenModelica's package manager installed under `~/.openmodelica/libraries`
("4.0.0+maint.om"), not `third_party/msl`. Rumoca and every FMU use the pinned
copy. Only the OpenModelica cross-checks are affected, and the two
copies are the same release line.

## Why this file exists (2026-12-10)

**Build & fly** on the Compose page failed with `MODELICA_LIBS is not set`.
Looking into it turned up that the project had never been self-contained:

- The **MSL** was expected in a directory named only in an untracked
  `tools/fmi/local.env`. No such file existed on this machine.
- **Rumoca** was whichever `rumoca` was on `PATH`: here `~/.cargo/bin/rumoca`,
  version 0.4.5 from July 2025, not the pinned fork (0.10.1 at `7b5f9ffc`).
  The next build would have failed, or produced different FMUs.
- **world** was read from `~/Documents/world`, a checkout outside the
  repository.
- The **Python packages** had no requirements file anywhere in the history.
  They were listed in prose in several READMEs, and three ArduPilot packages,
  MAVProxy, fmpy, rosbags and inception were not installed.
- `tools/test_sanity.py` used a venv at `/data/ardupilot-cpvehicle/venv` and
  stripped `~/bin` from `PATH` because a clang there broke the builds.

All of these are now pinned in the repository and set up by `./setup.sh`, as
described above. The rule in "Adding a dependency" keeps it that way.

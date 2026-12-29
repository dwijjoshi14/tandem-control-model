# Toolchain

## The decision

MATLAB and Simulink are not available, so this model is built with free tools:
Scilab with Xcos for the block diagram, and Python for the numbers that run in
CI. The page and the README will say Xcos, never Simulink. Calling an Xcos model
a Simulink model is a claim about a tool nobody used.

## Stage 1: nothing could be installed

- `sudo` is refused (the container runs with `no_new_privileges`), so no system
  package can be installed.
- The apt lists are empty and refreshing them needs the same root access.
- Scilab is not on pip.

## Stage 2: Scilab installs in userspace, Xcos still does not run

The official download was tried first:

```
https://www.scilab.org/download/2024.1.0/scilab-2024.1.0.bin.x86_64.tar.gz
  -> 302 to oos.eu-west-2.outscale.com
  -> 403 AccessDenied, 174 byte body
```

That mirror refused every request from here. Scilab 6.1.1 was then installed
from conda-forge with micromamba, which needs no root:

```bash
curl -Ls https://micro.mamba.pm/api/micromamba/linux-64/latest | tar -xj -C /tmp/mm bin/micromamba
export MAMBA_ROOT_PREFIX=/tmp/mamba
/tmp/mm/bin/micromamba create -y -p /tmp/scilab-env -c conda-forge scilab
/tmp/scilab-env/bin/scilab-cli -f script.sce -quit
```

It installs (1.8 GB) and it runs: `getversion()` reports `scilab-branch-6.1` and
`get_scicos_version()` reports `scicos4.4`. `scicos_simulate`, `scicos_block`,
`scicos_link` and `scicos_diagram` all exist in `scilab-cli`, so the solver and
the block structure are in the package.

What is not there, checked one by one:

| Item | Result |
| --- | --- |
| a diagram editor | no `scilab` GUI binary in the package, only `scilab-cli` |
| the block palettes | no `modules/xcos/palettes` directory; block functions load only from `modules/scicos_blocks/macros/*/lib` |
| reading a `.zcos` | `xcosDiagramToScilab` refuses: "function disabled in -nogui or -nwni mode" |
| writing a `.zcos` | no writer in this mode; `scicos_save` only converts a diagram to an mlist |
| a display server | no `Xvfb`, and conda-forge has no `xvfb` or `xorg-server` package |
| Java | not shipped with this package, so no GUI path even with a display |

A `.zcos` file is a zip with `content.xml` and `dictionary/dictionary.ser`.
Writing one by hand and never opening it would be exactly the blind file this
repository refuses to ship: a diagram that no tool has parsed is a claim, not an
artefact.

## Stage 3: the solver runs without a display after all

Stage 2 stopped one step too early. The editor is missing, but the solver is not,
and a diagram does not need the editor to exist. Three facts changed the day:

- `scicos_simulate` runs in `scilab-cli` once `loadXcosLibs()` has loaded the
  block libraries. Without that call it fails on the first block it meets
  (`Unknown block GENSIN_f`). With it, a diagram simulates.
- Every block in the palette is also a function that returns the block. For
  example `CONST_m('define')`, `SUMMATION('define')`, `DLR('define')`,
  `SampleCLK('define')`, `INTEGRAL_f('define')`, `TOWS_c('define')` and
  `CLKSPLIT_f('define')` all work here. Blocks and links are mlist structures, so
  a script can build a whole diagram, with no editor and no mouse.
- `save(file, 'scs_m')` writes the diagram in the container Scilab 6 uses
  (HDF5), and `load(file, 'scs_m')` reads it back. That is a round trip the
  script performs on itself before it simulates: the picture that runs is the
  picture that was written to disk.

So the diagram is built by code and run by the real Xcos solver:

```bash
scilab-cli -f xcos/build_tandem_joint.sce -quit
```

That prints 42 blocks and 56 links, saves and reloads `xcos/tandem_joint.sod`,
simulates 0.6 s in about a second and writes `data/xcos_step.csv`. The result is
in [results.md](results.md), stage 3. The `.sod` is 1.2 MB, nearly all of it block
graphics, so it is a build product and it is gitignored, like a compiled binary.
The script that makes it is the artefact.

What is still out of reach in this container, and what it costs:

| Item | State | Effect |
| --- | --- | --- |
| the diagram editor | absent, no GUI binary | the diagram cannot be drawn by hand, only by script |
| `xcosDiagramToScilab` | refuses in `-nwni` mode | a `.zcos` or `.xcos` file cannot be read here |
| the `.zcos` writer | part of the Java layer, absent | the saved file is `.sod`, not `.zcos` |
| opening the diagram on screen | needs a display | layout, colours and labels are untested |

The block positions in the script are chosen so a person can read the diagram
when it is opened in the editor: reference and loops on the left, plant on the
right, clocks along the bottom. That layout has not been looked at, because
there is nothing here to look at it with. It is the one claim on this page that
no check supports.

## Why the numbers live in Python

- CI can run Python in seconds and cannot run a GUI.
- The comparison against TANDEM-SIM is a numeric one, and the tool that produced
  the reference numbers is not the tool being checked.
- Scilab remains the deliverable for the block diagram, which is what an
  interviewer recognises as model based design.

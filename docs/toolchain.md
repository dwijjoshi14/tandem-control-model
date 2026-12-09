# Toolchain

## The decision

MATLAB and Simulink are not available, so this model is built with free tools:
Scilab with Xcos for the block diagram, and Python for the numbers that run in
CI. The page and the README will say Xcos, never Simulink. Calling an Xcos model
a Simulink model is a claim about a tool nobody used.

## Day 1: nothing could be installed

- `sudo` is refused (the container runs with `no_new_privileges`), so no system
  package can be installed.
- The apt lists are empty and refreshing them needs the same root access.
- Scilab is not on pip.

## Day 2: Scilab installs in userspace, Xcos still does not run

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
artefact. So the diagram is not in the repository yet.

## Day 3 prerequisite: a machine with a display

1. Install Scilab with Xcos from scilab.org (free, no licence, no account) on a
   desktop with a screen. The GUI build is the one that has the editor.
2. Build the day 2 diagram there: the dq plant and the three loops, with the
   same constants as `params/joint.json`.
3. Save it as `xcos/tandem_joint.zcos`, open it, and run it once from the Xcos
   menu. Record the exact version and the download link in this file in the same
   commit that adds the diagram.
4. Export the response to CSV (`scilab -nw -f script.sce` on that machine) and
   compare it with `model/control.py` at the same reference and the same limit.
   A diagram that has only been looked at is not checked.

Until that commit exists, the day 2 numbers are Python numbers, and the README
says so.

## Why the numbers live in Python

- CI can run Python in seconds and cannot run a GUI.
- The comparison against TANDEM-SIM is a numeric one, and the tool that produced
  the reference numbers is not the tool being checked.
- Scilab remains the deliverable for the block diagram, which is what an
  interviewer recognises as model based design.

# Toolchain

## The decision

MATLAB and Simulink are not available, so this model is built with free tools:
Scilab with Xcos for the block diagram, and Python for the numbers that run in
CI. The page and the README will say Xcos, never Simulink. Calling an Xcos model
a Simulink model would be a claim about a tool nobody used.

## What blocked day 1

Scilab could not be installed in the environment this repository was started in:

- `sudo` is refused (the container runs with `no_new_privileges`), so no system
  package can be installed.
- The apt lists are empty and refreshing them needs the same root access.
- Scilab is not available through pip, and the official Linux binary needs an
  install prefix that a normal user can write to but that was not available
  there either.

Rather than write a `.zcos` file that has never been opened, day 1 stops at the
plant and the check against the twin, which run without a GUI and without
Scilab. The diagram is day 2, on a machine where the tool can actually be run.

## Day 2 prerequisite

1. Install Scilab with Xcos (free, no licence, no MATLAB account).
2. Record the exact version and the download link in this file in the same
   commit that adds the diagram.
3. Export the diagram's response to CSV headlessly (`scilab -nw -f script.sce`)
   and compare it with `model/plant.py` using the same fixture. A diagram that
   has only been looked at is not checked.

## Why the numbers live in Python

- CI can run Python in seconds and cannot run a GUI.
- The comparison against TANDEM-SIM is a numeric one, and the tool that produced
  the reference numbers is not the tool being checked.
- Scilab remains the deliverable for the block diagram, which is what an
  interviewer recognises as model based design.

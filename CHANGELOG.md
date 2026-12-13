# Changelog

## Unreleased

OBJ and COLLADA meshes are now measured like STL, for both W035 and W040. OBJ uses the `v` lines; COLLADA uses the `POSITION` float arrays, scaled by `<unit meter>` and turned to Z up for `Y_UP` files. COLLADA files whose scene scales or rotates nodes are skipped. Each mesh is parsed once per run. On the corpus W035 goes from 56 to 68 files (335 to 646 links); the 311 new ones are all in the NASA R2 descriptions, mostly finger links that carry a 1e-3 kg·m² placeholder diagonal on 1 g or 50 g of mass; the flagged links run from 90x to 25000x what their meshes allow. W040 stays at 0. Corpus run takes 1.4 s instead of 0.8 s. `scripts/corpus.sh` runs under bash now (it used the `time` keyword).

W035 now covers STL mesh collisions, binary and ASCII. The mesh is compared as a solid box of its bounding box after `scale`. Meshes that W040 flags for size are skipped. On the 320-file corpus W035 now fires in 56 files (335 links, 151 of them on meshes, in 28 files): UR5 wrist links with 90x to 160x what their meshes allow, PR2 and Pioneer 3-AT links with 0.01 kg·m² or 1 kg·m² placeholder moments on a 0.1 kg mass, and a Kinova MOVO chassis of 44 kg with 2.7e-4x the inertia of its box.

## 0.2.0

New rule W035: when a link has a single box, cylinder or sphere collision, the declared inertia is compared with a solid body of that shape and mass, and a trace more than 10x off is reported. On the 320-file corpus it fires in 33 files (184 links): sensor frames with placeholder inertia on a 1 g or 100 g mass, gripper links with mass 1e-5 kg and identity inertia, and Robotiq finger links with 275x to 514x the rotational inertia their boxes allow. 32 rules now.

## 0.1.0

First release. 31 rules covering kinematic tree structure, joint definitions, inertial data, geometry and mesh files. Text, JSON and GitHub annotation output.

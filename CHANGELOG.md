# Changelog

## Unreleased

W035 now covers STL mesh collisions, binary and ASCII. The mesh is compared as a solid box of its bounding box after `scale`. Meshes that W040 flags for size are skipped. On the 320-file corpus W035 now fires in 56 files (335 links, 151 of them on meshes, in 28 files): UR5 wrist links with 90x to 160x what their meshes allow, PR2 and Pioneer 3-AT links with 0.01 kg·m² or 1 kg·m² placeholder moments on a 0.1 kg mass, and a Kinova MOVO chassis of 44 kg with 2.7e-4x the inertia of its box.

## 0.2.0

New rule W035: when a link has a single box, cylinder or sphere collision, the declared inertia is compared with a solid body of that shape and mass, and a trace more than 10x off is reported. On the 320-file corpus it fires in 33 files (184 links): sensor frames with placeholder inertia on a 1 g or 100 g mass, gripper links with mass 1e-5 kg and identity inertia, and Robotiq finger links with 275x to 514x the rotational inertia their boxes allow. 32 rules now.

## 0.1.0

First release. 31 rules covering kinematic tree structure, joint definitions, inertial data, geometry and mesh files. Text, JSON and GitHub annotation output.

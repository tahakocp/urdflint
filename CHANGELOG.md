# Changelog

## 0.2.0

New rule W035: when a link has a single box, cylinder or sphere collision, the declared inertia is compared with a solid body of that shape and mass, and a trace more than 10x off is reported. On the 320-file corpus it fires in 33 files (184 links): sensor frames with placeholder inertia on a 1 g or 100 g mass, gripper links with mass 1e-5 kg and identity inertia, and Robotiq finger links with 275x to 514x the rotational inertia their boxes allow. 32 rules now.

## 0.1.0

First release. 31 rules covering kinematic tree structure, joint definitions, inertial data, geometry and mesh files. Text, JSON and GitHub annotation output.

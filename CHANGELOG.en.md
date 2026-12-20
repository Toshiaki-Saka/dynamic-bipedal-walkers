**English** | [日本語](CHANGELOG.md)

# Changelog

The notable changes to this project are recorded in this file.
Version numbers follow [Semantic Versioning](https://semver.org/).

## [Unreleased]

### Added
- Preparation for the initial public release
  - C++ implementations of five dynamics models (rimless wheel; passive walking of point-foot / semicircular-foot compass bipeds; underactuated bipeds with a dynamic vibration absorber / knee joint)
  - Linear algebra with Eigen and numerical integration with Dormand–Prince RK45 (adaptive step)
  - Visualization scripts (Python) for each model
  - A full set of Japanese documentation (`docs/ja/`)
  - A full set of English documentation (`docs/en/`), plus English versions (`*.en.md`) of the README, CONTRIBUTING, CHANGELOG, and each model README, and English source-code comments
  - Release under the Apache License 2.0
- Model 6 (`6_Underactuated_Knee_Stairs`): the robot of model 5 climbing a staircase
- Model 7 (`7_Underactuated_Knee_ArmSwing`): the robot of model 5 with a torso and two arms, to examine what arm swing contributes
- Model 8 (`8_Underactuated_Knee_Running`): running with a flight phase, using the robot of model 7 with a smaller foot arc
- Model 9 (`9_Running_3D`): three-dimensional extension of model 8, with lateral balance by foot placement and the yaw and roll of the body
- Model 10 (`10_Backflip_3D`): backflip on the spot with the robot of model 9, with flat soles, actuated ankles and control of the thrust, tuck and landing

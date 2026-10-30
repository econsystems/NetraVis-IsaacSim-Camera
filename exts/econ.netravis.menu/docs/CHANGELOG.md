# Changelog

## [0.1.0]

- First public release.

### Update 2026-11-25 (same version)

- Camera asset now passes the NVIDIA Isaac Sim sensor asset validator: OmniSensorAPI and 30 Hz tick rate on every camera, a render product per camera, and complete pseudo-depth outputs. The IR lenses use the full-frame OpenCV pinhole form of the same equidistant lens, so Isaac Sim 6.2 renders the whole image (IR_Right valid depth 55 % to 72 % in our test scene). Prim names and paths are unchanged.
- IR dot projector ships visible with intensity 0 (off) and is switched on by setting `inputs:intensity` on both emitters to 1.0 (stored as `info:projector:on_intensity`).

### Update 2026-12-11 (same version)

- Camera asset: every part carries normals that match its faces, so all parts shade correctly in RTX.
- The hidden projector field-of-view cones and lens helper shapes are removed. The projector emitters, dot patterns, cameras, render products and ROS configuration are unchanged.
- The BMI055 IMU has a chip on the board at the IMU sensor position.
- The board plate, rubber and window adhesive have their own materials, with the same colours.
- Added semantic labels (camera class and Wikidata code on the root, a material label on every material), the +Y forward direction, `SimReady_Metadata`, and a nominal 1 g mass on the IMU rigid body.

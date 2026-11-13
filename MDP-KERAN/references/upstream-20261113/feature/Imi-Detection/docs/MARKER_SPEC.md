# Pallet ArUco marker

| Parameter | Value |
|---|---|
| OpenCV dictionary | `DICT_4X4_50` |
| ID | 17 |
| Marker side length for pose estimation | 0.100 m, measured across the outer black square |
| Black border | 1 module |
| White quiet zone | 1 additional module on each side, giving a total side length of 0.1333 m |
| Marker face centre in `pallet_link` | `[-0.302, 0, 0.070]` m |
| Mounting surface | Pallet approach face, between the fork pockets |
| Primary stream | `/camera2/image_raw` with `/camera2/camera_info` |

The tag's horizontal axis points to image right, parallel to pallet −Y. Its vertical axis points up, parallel to pallet +Z. The outward normal is pallet −X. The pallet coordinate origin is at its bottom centre. The fork pocket centres are at pallet Y = ±0.180 m with openings from Z = 0.020 to 0.110 m. These are geometric offsets in the pallet model. Vision provides the measured pose of that model relative to the robot.

The marker uses coloured Gazebo visuals on the pallet link and follows pallet motion. The 0.100 m black face sits 2 mm forward of the STL's approach face. The four white cells sit 0.2 mm further forward to keep the surfaces visually separate. The white backing stays between the fork openings. The model reads the marker data in `config/robot_parameters.json`.

![Reference pattern](aruco_4x4_50_id17.png)

The reference PNG uses the same payload and one-module borders. Use it as a synthetic detector input and label evidence from this image separately from Gazebo image tests. [OpenCV marker generation and detection](https://docs.opencv.org/4.x/d5/dae/tutorial_aruco_detection.html)

## Pose convention

Use the camera image timestamp and the corresponding optical frame, `camera2_optical_frame`. Its +X points right, +Y down and +Z forward. Detect ID 17 and use the black square corners in canonical top-left, top-right, bottom-right, bottom-left order. For `SOLVEPNP_IPPE_SQUARE`, use these object points in metres:

```text
[-0.05,  0.05, 0]
[ 0.05,  0.05, 0]
[ 0.05, -0.05, 0]
[-0.05, -0.05, 0]
```

The pose from PnP maps marker coordinates into camera optical coordinates. Use TF at the image stamp to express it in `fork_carriage_link`. Keep the detection age and validity available to the alignment controller. At low lift with the robot and pallet aligned, a marker centre ahead of the camera should have positive optical Z and near-zero optical X. [OpenCV square-marker pose conventions](https://docs.opencv.org/4.x/d9/d0c/group__calib3d.html)

## First Gazebo check

1. Start with `sensors:=true rviz:=true`. Add an RViz **Image** display for camera 2 and set Best Effort reliability.
2. With the forks low, confirm the black square and its white margin are visible between the slots. An aligned camera-to-tag range around 0.5 m gives an estimated 46 pixels across the black square. Treat 0.25 to 0.65 m as the first range to test.
3. Run the detector against the actual image and matching CameraInfo. Record the ID, pose frame, range and test evidence. Use the reference PNG for an independent test of the detector.
4. Use `pallet_marker:=false` for a missing-tag test. The perception module should report lost or invalid when its detection expires. Test short-range clipping as the robot approaches the insertion depth. At full insertion the camera can be too close to see all four marker corners.

The first camera check establishes visibility and detection in the Ubuntu renderer. Docking and pickup verification use separate integration tests.

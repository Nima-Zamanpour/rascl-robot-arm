# rascl_vision

Finds coloured cubes in pictures of an indexed plate. It uses no information about the
arm, so the camera can be mounted anywhere.

```bash
ros2 run rascl_vision cube_detector
```

| Topic | Type | |
|---|---|---|
| `camera/image_raw` | `sensor_msgs/Image` (`rgb8`) | in |
| `camera/camera_info` | `sensor_msgs/CameraInfo` | in |
| `cube_detections` | `vision_msgs/Detection3DArray` | out: colour, position and angle on the plate |
| `camera/annotated` | `sensor_msgs/Image` | out: the picture with the cubes marked |

## How it works

1. **Where is the camera?** The plate has 15 x 9 squares (A1 to O9) of 40 mm, each with
   its own ArUco marker. A few visible markers are enough to compute the camera position.
2. **Where are the cubes?** Colour separates them from the black and white plate.
3. **How are they turned?** A cube of known size on the plate has three unknowns: x, y
   and angle. They are adjusted until the outline of the cube matches the picture.

In the simulation the average error is 0.06 mm and 0.1 degrees (at most 0.7 mm and
1.1 degrees in 149 detections). A cube that is partly hidden or cut off by the edge of
the picture is not reported.

To print the plate, save the picture from `rascl_vision.plate.draw()`; it is 600 x 360 mm.

## Limits

- Tested with simulated pictures only.
- Lens distortion is not corrected.
- One size of cube, in blue, orange and green, standing directly on the plate.

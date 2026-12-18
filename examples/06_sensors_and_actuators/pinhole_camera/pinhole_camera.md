\page bitsim_example_pinhole_camera A pinhole camera at any tilt, on a robot or a drone

A camera on a robot that follows a line sees the floor ahead. How far ahead, and how finely,
depends on how the camera is mounted: straight down it sees a small patch at full detail; tilted
forward it sees further, in perspective, with less detail the further it looks. This example
mounts the same \ref bitsim::sensors::PinholeCamera "PinholeCamera" on a small robot three ways,
straight down and tilted 45 and 20 degrees below the horizontal, looks at a line that bends to the
left 0.4 m ahead, and compares what each sees. Then it puts the 20 degree camera on a drone that
rolls.

![What the camera sees straight down, at 45 and at 20 degrees, and from a drone](pinhole_camera_views.png)

The four images, left to right. Straight down the line is a band of constant width; tilted
forward it narrows with distance, and the bend comes into view; at 20 degrees the horizon is in
the image, with the sky above it. From the drone, rolled to its right, the horizon slants.

## What you need

bitsim built with OpenCV; see \ref bitsim_install.

## The camera

The camera comes in two parts. A \ref bitsim::sensors::PinholeCameraModel "PinholeCameraModel"
is its geometry: where each pixel looks, and where that ray meets the floor. It needs no image
library. A \ref bitsim::sensors::PinholeCamera "PinholeCamera" is the sensor: it holds a model and
takes pictures with OpenCV.

A pinhole camera has a focal length \f$f\f$ in pixels, here from its horizontal field of view,
\f$f = (W/2) / \tan(\mathrm{fov}/2)\f$ for an image \f$W\f$ pixels wide. It is mounted on a body,
`forward`, `left` and `up` of the body's origin, turned `yaw` from the body's heading, tilted
`tilt` below its horizontal and rolled `roll` about its optical axis. Where the camera is in the
world is the body's pose, a \ref bitsim::geometry::Pose3D "Pose3D", followed by the mount. A
robot on the floor has a planar pose, at z = 0 and level, so `up` is the camera's height above
the floor; a drone's pose has a height, a pitch and a roll.

The ray of a pixel leaves the camera and, if it points below the horizon, meets the floor at one
point. For a flat floor the map from the floor to the image is a homography, a 3 × 3 matrix
\f$H\f$ with

\f[
\begin{pmatrix} u \\ v \\ 1 \end{pmatrix} \sim H \begin{pmatrix} x \\ y \\ 1 \end{pmatrix},
\qquad H = K \begin{pmatrix} r_1 & r_2 & t \end{pmatrix}
\f]

where \f$K\f$ holds the focal length and the middle of the image, and \f$r_1, r_2, t\f$ come from
the camera's rotation and position in the world. `view` warps a
\ref bitsim::sensors::FloorImage "FloorImage" with it, so a picture costs the same whatever the
pose, and no 3D renderer is needed. The model's `floor_point` takes a pixel back to the floor, and
`to_pixel` takes a point to its pixel.

The pixels that see the floor are on one side of a straight line, the horizon; the others see the
sky. Without roll it is a row: tilted by \f$t\f$, \f$f \tan t\f$ rows above the middle of the
image, and straight down not in the image at all. When the camera rolls, the horizon slants. The
camera sees only the floor: walls and other bodies do not show in it.

Looking straight down, the homography is only a scale and a rotation: the camera then sees what a
\ref bitsim::sensors::DownwardCamera "DownwardCamera" sees, which is this camera with a tilt of
90 degrees.

In a robot file the camera is an entry of type `pinhole-camera`, with its angles in degrees:

@code{.json}
"front-camera": {
    "type": "pinhole-camera",
    "name": "FrontCamera",
    "image_width": 160,
    "image_height": 120,
    "field_of_view": 70.0,
    "forward": 0.1,
    "up": 0.15,
    "tilt": 45.0,
    "update_rate": 20.0
}
@endcode

## Running the example

@code{.sh}
./pinhole_camera
@endcode

It writes the four images side by side to `pinhole_camera_views.png`.

## Output

@code
A camera 15 cm above the floor, 70 degrees across, 160 x 120 pixels. The line
runs straight ahead for 0.4 m, then bends to the left.

Tilted 90 degrees down
  nearest floor seen [m]     0.022
  width seen there [m]       0.209
  one pixel there [mm]       1.305
  furthest floor seen [m]    0.178
  width seen there [m]       0.209
  one pixel there [mm]       1.305
  the line, ahead and to the left [m]: (0.17, 0.00) (0.14, 0.00) (0.11, 0.00) (0.09, 0.00) (0.06, 0.00) (0.03, 0.00)

Tilted 45 degrees down
  nearest floor seen [m]     0.147
  width seen there [m]       0.194
  one pixel there [mm]       1.213
  furthest floor seen [m]    0.576
  width seen there [m]       0.616
  one pixel there [mm]       3.850
  the line, ahead and to the left [m]: (0.48, 0.00) (0.35, 0.00) (0.28, 0.00) (0.23, 0.00) (0.19, 0.00) (0.16, 0.00)

Tilted 20 degrees down
  nearest floor seen [m]     0.237
  width seen there [m]       0.251
  one pixel there [mm]       1.569
  horizon row                17.916
  10 rows below it [m]       2.182
  width seen there [m]       2.794
  one pixel there [mm]       17.462
  the line, ahead and to the left [m]: (0.79, 0.04) (0.50, 0.00) (0.37, 0.00) (0.30, 0.00) (0.25, 0.00)

On a drone 1.5 m up, rolled 15 degrees
  horizon slant [deg]        -15.915
  horizon row, left edge     40.585
  horizon row, right edge    -4.753
  middle of the image, x [m] 4.379
  middle of the image, y [m] 0.402
  the line, in the world [m]: not seen

wrote the four images, side by side, to pinhole_camera_views.png
@endcode

Straight down, one pixel is 1.3 mm of floor everywhere, but the camera sees only 18 cm ahead:
the bend is out of sight. At 45 degrees it sees to 0.58 m, with pixels from 1.2 to 3.9 mm. At 20
degrees it sees to the horizon, but a pixel 10 rows below the horizon already covers 17 mm, and
the far end of the line is a few pixels: the line finder sees the bend begin, at 0.79 m, 4 cm to
the left.

On the drone, 1.5 m up and rolled 15 degrees to its right, the horizon runs from row 40.6 at the
left edge of the image to above its top at the right: a slant of 16 degrees, more than the roll,
because the camera is also tilted. Rolling to the right also turns the camera to the left: the
middle of the image is 0.4 m to the left of the drone's track. `dark_line_points` finds the line
from a pose like this too, and gives its points in the world; but from 1.5 m up the 3 cm line is one
or two pixels wide, less than the 2% of a band that it asks for, and it reports no line.

## Things to try

1. Mount the camera at 30 cm instead of 15. How far does each tilt see now, and how finely?
2. Narrow the field of view to 40 degrees. What happens to the horizon row at 20 degrees?
3. Turn the camera 30 degrees to the left with `yaw`. Where does the line appear in the image?
4. Fly the drone at 0.5 m, or pass a smaller `min_share` to `dark_line_points`. Does it find the
   line now?

## The code

\include pinhole_camera.cpp

# tracked_robot_gz_plugins

`TrackAnimator` - a Gazebo Harmonic system plugin. It makes the tread lugs of the tracks visibly circulate:
every step it reads the drive-roller joint angle, converts it to belt travel (s = R * theta) and moves each lug
visual (`<prefix>_lug_<i>`) along the rounded-triangle belt path. It changes VISUALS only - physics is untouched.

Requires the dev headers: `sudo apt install libgz-sim8-dev` (normally already pulled in by ros-jazzy-ros-gz).

`BeltTorqueBudget` divides each side's roller-equivalent effort among its five velocity-controlled contacts. A contact that slows relative to its commanded speed receives a larger share. The sum of the limits stays at sprocket torque × roller radius / effective sprocket radius. The speed-error weighting approximates how a belt transfers drive to loaded contacts.

The path maths (`BuildPath`) mirrors `build_path()` in tracked_robot_description/scripts/generate_meshes.py -
keep the two in sync if you ever change the track geometry.

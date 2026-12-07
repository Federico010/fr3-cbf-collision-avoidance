# Closed-loop test scene (CPU only)

Runs the real pipeline nodes unchanged — `ee_pentagon_velocity_commander`, `real_time_distance`,
`cbf_avoidance_controller` — against a simulated scene, without the robot or the camera:

- `tas_scene.py plant`: kinematic FR3 that integrates the commanded joint velocity at 500 Hz;
- `tas_scene.py camera`: synthetic depth from the calibrated camera (848x480, 16UC1 mm) with a floor,
  a wall and a vertical obstacle (r = 8 cm, 1.8 m) that steps in front of the pentagon at 15-25 s,
  stays until 45 s and leaves; it also records the **true** distance between the obstacle and the
  FR3 collision meshes, next to the distance perceived by `real_time_distance`.

```bash
# inside the Docker image of this repository, workspace built; the repository at /overlay_src/src/tas
./run_scene.sh bypass fixed /out/run_bypass_fixed.json 70   # nominal motion only
./run_scene.sh cbf    orig  /out/run_cbf_orig.json    70    # CBF as used in April 2026
./run_scene.sh cbf    fixed /out/run_cbf_fixed.json   70    # CBF with the constraint-scaling fix
python3 tas_plot.py /out/ .                                 # sim_closed_loop_{light,dark}.png
```

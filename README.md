# arena_detectors_dr_spaam

[DR-SPAAM](https://github.com/VisualComputingInstitute/2D_lidar_person_detection) (Jia, Hermans and Leibe, IROS 2020) 2D-lidar person detector as a ROS 2 node. It reads a robot's `LaserScan` and publishes the people it finds as `vision_msgs/Detection3DArray` on `people_detections`, in the lidar frame, with the scan's stamp and a confidence score per person. The `perception_node` in `arena_planners` turns these into `perceived_peds`.

## Weights

The JRDB-trained checkpoint (360 degree scans) is downloaded once into Arena's data directory:

```sh
mkdir -p /opt/arena_ws/data/models/dr_spaam
uv run --no-project --with gdown python -c "import gdown; gdown.download(id='1gH_pdxUC8diIFUe3_Ky8QiVVCyiR3500', output='/opt/arena_ws/data/models/dr_spaam/ckpt_jrdb_ann_dr_spaam_e20.pth')"
sha256sum /opt/arena_ws/data/models/dr_spaam/ckpt_jrdb_ann_dr_spaam_e20.pth
# 1b62e50d9bcb954975bda28610e09921e8bde94216b0a291a704a579690b6324
```

## Run

```sh
colcon build --symlink-install --packages-select arena_detectors_dr_spaam
PREFIX=$(ros2 pkg prefix arena_detectors_dr_spaam)
$PREFIX/lib/arena_detectors_dr_spaam/venv/bin/python $PREFIX/share/arena_detectors_dr_spaam/detector_node.py \
    --ros-args -r __ns:=/arena/env_0/arena_env_node/jackal
```

The node runs the package venv's Python directly, not `ros2 run <pkg> python`: that wrapper clears `PYTHONPATH`, which suits planners (they never import ROS) but hides `rclpy` from a ROS node. The venv adds DR-SPAAM; ROS comes from the sourced environment.

| Parameter | Default | Meaning |
|---|---|---|
| `checkpoint` | `/opt/arena_ws/data/models/dr_spaam/ckpt_jrdb_ann_dr_spaam_e20.pth` | Weights file |
| `input_topic` | `lidar` | LaserScan to read |
| `conf_threshold` | `0.5` | Detections below this confidence are dropped (chosen for Gazebo, where people have animated legs) |
| `num_beams` | `1091` | Beams the scan is resampled to (the JRDB training resolution) |

Detections are published on `people_detections` in the node's namespace.

`robot.mobile.peds:=perceived robot.mobile.detector:=dr_spaam` (the default detector) starts this node for the robot automatically: Arena reads `detector.yaml`, passes the robot's `laserscan` topic as `input_topic` and runs `detector_node.py` with this package's venv.

## License

GPL-3.0, as upstream, see [LICENSE](LICENSE).

# arena_detectors_dr_spaam

Finds people in a 2D lidar scan with [DR-SPAAM](https://github.com/VisualComputingInstitute/2D_lidar_person_detection) (Jia, Hermans and Leibe, IROS 2020). It is the default people detector of [arena_planners](https://github.com/arena-planners/arena_planners#people-perception), where the install steps are.

```sh
arena launch sim:=gazebo robot:=jackal robot.mobile:=drl robot.mobile.planner:=hmpnav robot.mobile.peds:=perceived robot.mobile.detector:=dr_spaam
```

It publishes `vision_msgs/Detection3DArray` on `people_detections`, in the lidar's frame.

| Parameter | Default | Meaning |
|---|---|---|
| `checkpoint` | `model/ckpt_jrdb_ann_dr_spaam_e20.pth` | Weights file, from [weights.yaml](weights.yaml) |
| `input_topic` | `lidar` | LaserScan to read |
| `conf_threshold` | `0.5` | Lowest score of a published detection |
| `num_beams` | `1091` | Beams the scan is resampled to |

GPL-3.0, as upstream, see [LICENSE](LICENSE).

# Gazebo load models

This directory has the Gazebo models of the QR-labelled loads. The world and the launch files
find them through `model://` URIs.

| Model | Purpose |
|---|---|
| `qr_load_box_a`, `qr_load_box_b`, `qr_load_box_c` | Loads of the default mission: one pallet and one box with a QR label |
| `qr_load_box_d` to `qr_load_box_f` | Loads of the mission `racks` |
| `qr_load_box_g` to `qr_load_box_i` | Loads of the mission `racks_pick` |
| `qr_load_box_j` to `qr_load_box_l` | Loads of the mission `racks_east` |
| `qr_load_box_r`, `qr_load_box_s`, `qr_load_box_x` | Loads of the handover mission `big_handover` and of its baseline `big_handover_solo` (the label names the dock ramp, not the transfer station) |
| `qr_load_big_1` | The joint load of the mission `carry`: one rigid model (pallet 0.8 x 2.4 m) with one QR label for each part (`BOX_M1`, `BOX_M2`) |
| `qr_load_decoy_malformed` | Test decoy: the QR payload is not valid |
| `qr_load_decoy_unknown_box` | Test decoy: the QR payload has a box ID that is not in the mission |

Each model has `model.config`, `model.sdf` and a QR texture in `materials/textures/`. The QR
label is on the front (+x) face of the box. Only the camera image identifies the box.

Do not edit these files manually. The script `forklift_simulation/scripts/generate_load_models.py`
makes them from all the mission files `forklift_task_manager/config/warehouse_mission*.yaml` and
from `forklift_simulation/config/test_decoys.yaml`. After you change a mission, run the script
again:

```bash
python3 src/forklift_simulation/scripts/generate_load_models.py
```

The test `forklift_simulation/test/test_load_models.py` fails if the models are not current.

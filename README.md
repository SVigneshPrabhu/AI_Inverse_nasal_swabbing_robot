# AI_Inverse_nasal_swabbing_robot

> **Scope.** Hackathon prototype and proof of concept. All work was carried out on a 3D-printed dummy head. The system is not a medical device and has not been tested on a person.

![Vignesh working with the NormaCore ElRobot arm during the hackathon](docs/hackathon-arm.svg)

![ElRobot arm, cameras and 3D-printed dummy head used for the swab-approach prototype](docs/dummy-head-setup.svg)

## 1. Overview

A recorded pose replay is open-loop: the arm repeats the same joint targets regardless of whether the tool is present or the target has moved. This project investigates a closed-loop alternative for a swab-approach task. A camera-based detector decides whether the arm may proceed, and the arm holds when the required information is missing or out of tolerance.

The system consists of:

1. A YOLO object detector that locates the swab tip and the nose tip in the image of a fixed camera.
2. A state machine that plays recorded arm poses only while a set of checks pass.
3. A distance gate at the final approach pose. If it fails, the arm holds and a 7-inch display instructs the operator (for example, to move the head closer and align it with the markings).
4. A start signal to a separate end-effector controller (a linear stage carrying the swab). The arm receives no commands until the end effector reports completion.
5. A return to the home pose, a waiting period, and a new check.

The code was developed under hackathon time constraints. Some values are hard-coded and test coverage is limited. Section 3 lists which parts were verified on hardware and which were not.

## 2. Team

- Vignesh Prabhu Shanmugam
- Tanveer Ashiq
- Robin Jacob
- Midhun Baby

## 3. Project Status

| Component | Status |
|---|---|
| Detector (Camera 1) | Trained on 200 annotated images and evaluated live in a limited manual test. Retraining is required for the final end-effector hardware. |
| Arm control | Implemented and used to replay recorded poses on the physical follower arm. |
| Control program (`main_control.py`) | Executed end to end in dry-run mode (full logic and display, no arm motion). A full run with the physical end effector is pending. |
| 7-inch display | Implemented. Layout verified on rendered images at three resolutions; verification on the physical display is pending. |
| End effector (linear stage) | Hardware in fabrication, electronics and firmware in progress. The controller-side interface is implemented against a proposed protocol and simulated. It has not been tested with the physical controller. |
| Camera 2 (on the end effector) | Mounted. Its live image is shown on the display. No detector and no distance estimation yet. |
| Distance check | Currently the pixel distance between swab tip and nose tip in Camera 1. No metric (mm) calibration yet. |

## 4. System Description

### 4.1 Architecture

```
 Camera 1 --> YOLO (swab_tip, nose_tip) --+
                                          v
 saved reference positions --> state machine (main_control.py) --> status display (7 inch)
                                          |
             +----------------------------+---------------------------+
             v                            v                           v
       follower arm                 end effector                 Camera 2 image
   (windows_arm.py, serial)    (end_effector.py, RUN/DONE)     (display only, for now)
```

### 4.2 Operating cycle

1. **Check (IDLE).** `swab_tip` and `nose_tip` must both be detected with confidence of at least 0.6, within 40 px of their saved reference positions, for 10 consecutive frames. The reference positions are saved with the `r` key.
2. **Approach.** The arm plays `initial`, `above_tool`, `at_tool`, `grasp`, `lift` and `near_nose` from `poses_spot1.json`. By default, each move requires a keypress.
3. **Distance gate at `near_nose`.** The gap between swab tip and nose tip must be inside the configured band, the nose must still be at its reference position, and the condition must hold for 10 consecutive frames. Otherwise the state is HOLD: the arm remains in place and the display shows the required correction. If the gate does not pass within 60 s, the cycle stops.
4. **End effector.** A start signal is sent. The arm receives no commands until the end effector reports completion. A missing report within the timeout results in an error state.
5. **Return.** The arm moves to `home`, waits 2 minutes (configurable) and returns to step 1.

### 4.3 Fault handling

Missing information always leads to a hold or an error state, never to continuation. This covers: camera failure, lost detection, arm motor error, a move that does not arrive in time, an end-effector fault or timeout, and an operator stop.

## 5. Hardware and Software Environment

| Item | Details |
|---|---|
| Arm | NormaCore ElRobot follower arm: 7+1 DoF, eight Feetech ST3215 servos (IDs 1 to 8, ID 8 is the gripper). Joint ranges calibrated in NormaCore Station. The servos are driven directly from Python at 1,000,000 baud. Station and the Ubuntu VM were used only for calibration and teleoperation. |
| Cameras | Two USB cameras at 1280x720. Camera 1 is fixed and observes the scene. Camera 2 is mounted on the end effector. |
| Display | Waveshare 7-inch HDMI LCD. |
| Computer | Windows laptop with an NVIDIA GeForce GTX 1650 (4 GB). |
| Software | Python 3.14, PyTorch 2.14.1 (CUDA 12.6 build), Ultralytics 8.4 (YOLO11n), OpenCV, pyserial. |

## 6. Repository Structure

| File | Purpose |
|---|---|
| `main_control.py` | Control program: state machine, distance gate, status display. |
| `windows_arm.py` | Direct serial control of the follower arm: read positions, replay and record poses. Includes range checks, motor-error checks and a hold-on-fault stop. |
| `end_effector.py` | End-effector link: a simulated version for testing and a serial version following the protocol in Section 10. |
| `cam2_gate.py` | Placeholder for the Camera 2 distance check. Not implemented; `--cam2 on` intentionally refuses to start. |
| `capture.py` | Saves photos from Camera 1 (space to save, q to quit). |
| `make_dataset.py` | Builds a YOLO train/validation folder and `data.yaml` from `photos/images` and `photos/labels`. Also writes preview images with the boxes drawn for class-name verification. |
| `live_test.py` | Runs the trained detector live and shows the swab-to-nose gap. Display only. |
| `cam_scan.py` | Lists the cameras OpenCV can open and saves one image from each. |
| `two_cams.py` | Reports format, frame rate and brightness of one or two cameras. |
| `make_points.py` | Writes `poses_spot1.json` from recorded joint values. |
| `vision_control.py` | First prototype, which sent commands to a server on the Ubuntu VM. Superseded by `main_control.py` and kept for reference. |

## 7. Installation

```powershell
python -m venv venv
.\venv\Scripts\Activate.ps1
python -m pip install ultralytics opencv-python pyserial pytest
```

On the development machine, the default pip installation of PyTorch was a CPU-only build, which would have made training run on the CPU without warning. It was replaced with the CUDA build:

```powershell
python -m pip uninstall -y torch torchvision
python -m pip install torch torchvision --index-url https://download.pytorch.org/whl/cu126
python -c "import torch; print(torch.__version__, torch.cuda.is_available())"
```

Camera indices assigned by Windows can change when a camera is reconnected. Run `python cam_scan.py` before each session and pass the correct index with `--camera`.

## 8. Object Detection

### 8.1 Dataset

200 photos from Camera 1 (1280x720) showing the robot, the dummy head and the dummy tool, captured with `capture.py`. Each photo carries two bounding boxes in YOLO format: class 0 `swab_tip` and class 1 `nose_tip`. The split is 160 training and 40 validation images (random, fixed seed), created by `make_dataset.py`.

### 8.2 Training

YOLO11n, initialised from the pretrained weights:

```powershell
yolo detect train model=yolo11n.pt data=yolo_data\data.yaml epochs=50 patience=15 imgsz=960 batch=4 workers=2 device=0 amp=False name=swab_nose2
```

- `imgsz=960`: the swab tip is only about 24 px tall in a 720p frame and shrinks to about 12 px at 640.
- `batch=4`: `batch=8` exhausted the 4 GB of GPU memory.
- `amp=False`: mixed precision is known to cause problems on GTX 16-series GPUs.
- The run ended at epoch 16 of 50 because the host ran out of RAM (the Ubuntu VM was open at the same time). The checkpoint from epoch 13 (`best.pt`) is the one in use.

### 8.3 Results and their limits

On the 40 validation images, mAP50 reached 1.0 and mAP50-95 reached approximately 0.99 at epochs 13 to 15. These images come from the same session and scene as the training images, so the figures indicate that the model fits this setup and do not demonstrate generalisation. Live testing on Camera 1 gave partly satisfactory results and has not been quantified.

## 9. Usage

### 9.1 Dry run (no arm motion)

```powershell
python main_control.py --dry-run --gap-max 150 --camera 1 --cam2-view 2 --screen 1024x600 --fullscreen
```

### 9.2 With the arm

The COM port can change; list the ports with `python windows_arm.py ports`.

```powershell
python main_control.py --port COM13 --gap-max 150 --camera 1 --cam2-view 2 --screen 1024x600 --fullscreen
```

`--gap-max 150` is a placeholder. Set it from the gap shown in the Camera 1 image at the position considered acceptable. `--gap-min` is optional.

### 9.3 Keys (click the window first)

| Key | Action |
|---|---|
| `r` | Save the current swab and nose positions as the reference (idle only). |
| `g` | Start a cycle when the status is READY. |
| `y` | Confirm the next step: arm torque on, each move, end-effector start. |
| `h` | After a stop, move to the home pose. |
| `x` | Stop. The arm holds and the end effector receives STOP. |
| `q` | Quit. The arm keeps holding its last position. |

### 9.4 Selected options

| Option | Meaning |
|---|---|
| `--auto` | No keypress for each move or for the end-effector start. |
| `--auto-restart` | Start the next cycle automatically. |
| `--wait` | Seconds between cycles (default 120). |
| `--gate-timeout` | Seconds to wait at the nose for the gate (default 60). |
| `--end-effector COMxx` | Use the real end-effector controller instead of the simulated one. |
| `--screen`, `--fullscreen`, `--display-x` | Display resolution, full-screen mode, and placement on an extended screen. |

### 9.5 Recording poses

```powershell
python windows_arm.py save COM13 poses_new.json
```

This releases the servo torque. Support the arm by hand before confirming.

## 10. End-Effector Interface

The controller needs three calls: `start()`, `status()` and `stop()`. For the physical controller, the following text protocol over USB serial (115200 baud) is proposed:

| Direction | Message | Meaning |
|---|---|---|
| PC to controller | `RUN` | Start the timed sequence. |
| PC to controller | `STOP` | Abort; retract if the hardware allows. |
| Controller to PC | `BUSY` | Optional, sent while running. |
| Controller to PC | `DONE` | Sequence finished and stage back at its start position. |
| Controller to PC | `FAULT <text>` | An error occurred. |

The end-effector servos provide no position feedback. `DONE` therefore only indicates that the timer has elapsed, not that the stage has physically retracted (see Section 12).

## 11. Safety Considerations

Implemented:

- Moves require confirmation by default. Arm torque is enabled only after an explicit keypress.
- Joint targets outside the calibrated ranges are rejected. Motor error flags stop the run. A move that does not arrive in time stops and holds the arm.
- A check must pass for 10 consecutive frames; a single good frame has no effect.
- The arm receives no commands while the end effector is running.

Not implemented:

- Force or contact sensing.
- A hardware emergency stop independent of the PC. The arm's power switch serves as the emergency stop.
- Any safety certification.

The arm's positioning accuracy is approximately 1 to 2 cm, which is insufficient for contact near a face. The system must therefore only be used with a dummy.

## 12. Known Limitations

- **Distance measure.** The distance is a 2D pixel gap between two detections in Camera 1. It is meaningful only if Camera 1 views the approach from the side, and it is not calibrated to millimetres.
- **Camera 2.** It currently provides an image only; no measurement is derived from it.
- **End-effector integration.** The serial interface has not been run against the physical controller. Until then, a simulated end effector waits a few seconds.
- **Open-loop end effector.** Retraction cannot be confirmed without feedback. A limit switch and a mechanical end stop on the stage are recommended.
- **Taught poses.** The arm replays recorded poses; there is no inverse kinematics. In the first recording, joint 7 was outside its calibrated range for some poses, and `make_points.py` clips it, which changes those poses by approximately 19 to 26 degrees. `lift`, `near_nose` and `home` should be re-recorded with joint 7 below 2900.
- **Detector scope.** It was trained with the dummy tool and the stock gripper. The printed end effector looks different, so retraining is required.
- **Frame rate.** With both cameras open, loop rates of 5 to 8 fps were measured and the cause was not determined (shared USB bandwidth and low light are plausible). End-to-end detection speed has not been measured. At this rate, 10 stable frames take roughly 1.5 to 2 seconds.
- **Blocking moves.** While the arm moves, the window does not update and keypresses are ignored.
- **Tool return.** The arm does not return the tool. After `home` the gripper still holds it, so it must be returned manually before the next cycle.
- **Testing.** Hardware-free pytest tests cover the perception-gate logic in `main_control.py` (confidence threshold, reference-position tolerance, ten consecutive frames, gap band, missing-detection hold and gate timeout). Run them with `python -m pytest -q`; no camera, arm or model weights are needed. Hardware components were verified by manual runs and the dry run.
- **Licence of the detector.** Ultralytics YOLO is licensed under AGPL-3.0. Commercial use would require an enterprise licence or a different detector.

## 13. Future Work

**Near term**

1. Complete the end effector, connect its controller using the protocol in Section 10, and add a limit switch for "retracted" and a mechanical end stop.
2. Collect about 200 new Camera 1 images with the real end effector (retracted and extended, varied head angles and lighting). Retrain from the current weights and hold out a complete session for validation.
3. Calibrate pixels to millimetres with an object of known size, and derive the allowed gap from the stage stroke.
4. Annotate Camera 2 images, train a detector for it, and estimate the distance to the nose (apparent size at a fixed pose, a time-of-flight sensor, or an ArUco marker as a first reference). Require both checks to pass.
5. Measure frame rate and latency, introduce threaded capture for both cameras, and identify the cause of the low frame rate with two cameras.
6. Add a tool-return sequence, non-blocking moves so the stop key works during motion, per-cycle logging, and automated tests.

**Medium term**

7. Camera calibration and hand-eye calibration, combined with inverse kinematics (the URDF is available in the NormaCore repository), to replace taught poses by small supervised corrections based on the arm camera.
8. Estimate nose orientation in addition to position, using keypoint annotations (nostrils, nose tip, bridge) and a pose model.

**Long term**

9. Force or contact sensing and a compliant end effector. Any use beyond a dummy would additionally require independent hardware safety and formal validation, which are outside the scope of this repository.

## 14. Acknowledgements and Licences

- Arm hardware and software: [NormaCore](https://github.com/norma-core/norma-core) (ElRobot).
- Object detection: [Ultralytics YOLO](https://github.com/ultralytics/ultralytics) (AGPL-3.0).
- Parts of the code were developed with the assistance of an AI tool (Claude) and were executed and adjusted by the team on its own hardware.
- Repository licence: to be decided. The AGPL-3.0 licence of the detector should be considered when choosing one.

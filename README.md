# M043 UAV Search and Rescue: Ground Station and Payload Software

Software for the KFUPM senior design project M043, an autonomous hexacopter that finds people using an RGB camera and a thermal camera. The drone streams both cameras to a ground station over an encrypted Wi-Fi link. The ground station detects people in the RGB view, confirms each one against the thermal image, and raises an alert. Everything runs offline.

## How it works

- **Drone (Raspberry Pi 4B):** captures the Camera Module 3 Wide at 1600x900 and the 640x512 thermal camera, both at 30 fps. The RGB stream uses the Pi's hardware H.264 encoder. Both streams are wrapped in MPEG-TS and sent over UDP.
- **Link:** `aes_link.py` encrypts every packet with AES-256-GCM on the Pi and decrypts it on the Mac. Each packet carries a fresh 12-byte nonce and a 16-byte authentication tag, so a forged or wrong-key packet is dropped. The Pi runs its own Wi-Fi access point, so no router is needed.
- **Ground station (MacBook, Apple MPS):** `gs.py` receives both streams, crops the RGB frame to the thermal field of view, runs the YOLO detector, and checks each detection for a heat signature. Five confirmed frames in a row raise an alert. Lost streams reconnect on their own.
- **Spec board:** `gs.py` serves a page at http://127.0.0.1:8080 with the live video, the camera frame rates, and the project specifications with their live measurements and test buttons.

## Repository layout

```
ground/    gs.py, ui.html, specs_external.json, aes_link.py, best.pt   (MacBook)
air/       start_streams.sh, m043-streams.service, setup_ap.sh,
           ground-station.conf, telemetry.py   (Raspberry Pi)
tools/     pcap_check.py, dropout_test.sh, templog.sh   (verification tests)
training/  train_visdrone.py                    (detector training on Kaggle)
evidence/  bench test logs and packet captures (5 to 16 Nov 2026)
```

`aes_link.py` runs on both machines. Copy the same file to the Pi.

## Requirements

- Raspberry Pi 4B with Raspberry Pi OS Lite 64-bit, Camera Module 3 Wide, a 640x512 UVC thermal camera, and an RTL8812AU USB Wi-Fi adapter for the access point
- MacBook with Apple Silicon and Python 3.10 or newer
- The trained detector weights, `ground/best.pt` (included; retrain with `training/train_visdrone.py`)

## Setup

1. **Key.** Make one 32-byte key and put the same file on both machines. Never commit it.
   ```bash
   head -c 32 /dev/urandom > aes.key
   ```
   It goes in `ground/` on the Mac and in the home folder on the Pi (`chmod 600 ~/aes.key`).
2. **Pi.** Copy `air/*` and `ground/aes_link.py` to `/home/team043/`, then:
   ```bash
   sudo ./setup_ap.sh "your-wifi-password"
   sudo cp m043-streams.service /etc/systemd/system/
   sudo systemctl enable --now m043-streams
   ```
   Edit `ground-station.conf` with your Mac's Wi-Fi address first, so the Mac always gets 10.42.0.50.
3. **Mac.**
   ```bash
   pip install -r requirements.txt
   ```

## Usage

Join the **M043-UAV** Wi-Fi on the Mac, then in `ground/` run these in two terminals:

```bash
python aes_link.py rx
python gs.py
```

Open http://127.0.0.1:8080. The Pi starts streaming on its own when it boots.

Useful options:
- `--conf 0.2` sets the detector confidence threshold. The VisDrone model works best around 0.2.
- `--model yolov8n.pt --classes 0` uses the stock COCO model, which is better for people at eye level.
- `--tag night` labels recordings. Press **Record** on the page to save paired RGB and thermal frames for training.
- `--window` also opens the OpenCV window, with keyboard controls.

## Calibration

The thermal camera sits next to the RGB camera, so the two images are slightly offset. Each unit needs its own offset, and it should be set again whenever a camera is remounted.

1. Place a warm target with sharp edges about 5 m from the cameras, such as a person or a heated metal plate.
2. Start `gs.py` and open the page.
3. Use the alignment arrows (or W, A, S, D) until the boxes in the thermal panel sit on the warm target.
4. The offset is saved to `ground/calibration.json` after every change and loaded at every start. The events log records each change.
5. Check the result at two more distances. If the target drifts by more than 10 px, note it in the test log.

## Release procedure

1. Run the acceptance test on the real hardware:
   - both cameras at 30 fps on the page header
   - **Send forged packets** rejects all 50 packets
   - **Run dropout test** restores both streams within 10 s
   - a person in view raises an alert, and an empty scene raises none
2. If the detector changed, validate it on the held-out top-down test set and keep the old weights until the new ones match or beat them.
3. Update `VERSION` in `gs.py`, commit, and tag the release:
   ```bash
   git tag v3.1.0 && git push --tags
   ```
4. Copy the tagged files to the Pi and restart the service:
   ```bash
   scp air/start_streams.sh ground/aes_link.py team043@10.42.0.1:~/
   ssh -t team043@10.42.0.1 'sudo systemctl restart m043-streams'
   ```
5. `gs.py` writes its version to the events log at start, so every test run can be traced back to a release.

## Verification results (bench, 5 Nov 2026)

The logs and packet captures behind these results are in `evidence/`.

| Requirement | Result |
|---|---|
| Fully offline operation | No internet route, ground station held only inbound UDP sockets, 29.9 fps |
| 30 fps dual-stream processing | 29.8 fps over 12 min, p95 29.2 ms per frame |
| AES-256 link | Air packets at 8.000 bits/byte entropy, wrong key rejected 100 % |
| Reconnection within 10 s | Mean 2.37 s, worst 2.66 s over 5 dropouts |
| At most 1 false alert per mission | 0 alerts in 12 min, 525 decoy frames rejected |
| Detection within 5 s | 0.51 s glass to glass, about 0.7 s to alert |

## Limitations

- The VisDrone detector is trained on top-down drone footage. It misses people seen close up at eye level.
- The Wi-Fi access point link is meant for short range. Longer range needs a dedicated radio link.
- Detections are not yet georeferenced. That needs MAVLink telemetry from the Pixhawk.
- The Pi needs active cooling to reach the 50 C end of the operating range.

## Credits

Built with Ultralytics YOLO, OpenCV, FFmpeg and the Python `cryptography` library. The detector was trained on the VisDrone2019 dataset.

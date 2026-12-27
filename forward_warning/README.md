# Car-ahead warning from a single dashcam

Watches ordinary dashcam video, finds the vehicle in your lane, estimates how
far away it is and how soon you would hit it, and warns when that time drops
below 3 seconds. It was tested on real California driving, with the car's own
radar as the answer key.

<p align="center"><img src="../docs/media/car_ahead_warning.gif" alt="Warning demo on real dashcam video"></p>

"Radar --" in the demo means that the radar could not settle whether something
was in the lane. The radar is only used for scoring, never by the warning.

## Results on the test clips

Settings were tuned on chunks 1 and 3 of comma2k19 and frozen before the test
clips, from the other eight chunks, were scored.

| Question | Result |
| --- | --- |
| Vehicle in the lane within 60 m, found at about the right distance | 91.9% of 7,802 frames |
| Lane clear, but a vehicle reported within 60 m | 2.7% of 4,724 frames |
| Distance error | 5% median, 18% at the 90th percentile |
| Moments when the radar measured under 3 s to impact | 6 of 6 warned, 0.25 s before the radar crossed 3 s (median) |
| False warnings in 36 minutes of random driving | 4, plus 4 the radar could not settle |
| Speed | 173 ms per frame on a 4-core 2.1 GHz cloud CPU |

The first three rows and the false warnings come from 72 random 30-second
clips. The 6 urgent moments are all there are in the roughly 27 hours of logs
in those eight chunks, so 6 of 6 is encouraging but far too few to prove
reliability.

Found by distance: 98% up to 20 m, 94% at 20 to 40 m, 89% at 40 to 60 m and
57% at 60 to 80 m. Without the gyro (`--straight`), the 60 m figure drops from
91.9% to 81.5%, because the lane is then taken as straight in curves.

42% of random frames are not scored: the car was nearly stopped, the radar was
ambiguous, or the vehicle was more than 60 m away.

## Known weaknesses

- **Too many false warnings for a product.** Three of the four came from one
  night clip, where the car ahead was really pulling away.
- **Night glare.** In one tuning clip, brake-light glare hid the car ahead and
  no warning came.
- **Beyond 60 m** detection falls off quickly.
- **Oncoming traffic** is ignored on purpose when the ego speed is known.
- Tested on two cars on Californian roads only. Snow, heavy rain and European
  roads are untested. This is a demo, not a safety system.

## How it works

1. **Detector:** [RF-DETR Nano](https://github.com/roboflow/rf-detr) finds
   cars, trucks, buses and motorcycles in a crop around the road ahead.
2. **Tracker:** a Kalman filter follows how fast each box grows. That growth
   gives time to impact without knowing the size of the vehicle.
3. **Lane check:** the gyro and speed predict the path, and a vehicle counts
   only when it is within 1.2 m of that path.
4. **Warning:** three frames in a row under 3 s to impact.

It replaces the job Qwen3.5-2B had in this repository (is a vehicle in my
lane?). The two have not been compared on the same frames.

## Run it

```bash
pip install -r forward_warning/requirements.txt
python -m forward_warning.run_video drive.mp4 --out warned.mp4 --hfov 65 --horizon 0.45
```

The model (108 MB) downloads on first use. `--hfov` is the camera's horizontal
field of view. `--horizon` is the height of the horizon in the picture, from 0
at the top to 1 at the bottom. Distances depend on both. `run_video` has no
gyro input, so it is weaker in curves than the results above.

Repeat the test (downloads about 4 GB, then about an hour on 4 CPU cores):

```bash
python -m forward_warning.evaluate forward_warning/splits/test_random.txt
python -m forward_warning.evaluate forward_warning/splits/test_closing.txt
python -m pytest tests/test_forward_warning.py
```

Saved output: [`results_random.json`](results_random.json) and
[`results_closing.json`](results_closing.json).

## Licences

- RF-DETR Nano: Apache 2.0, using the
  [ONNX export](https://huggingface.co/onnx-community/rfdetr_nano-ONNX).
- Video and logs: [comma2k19](https://github.com/commaai/comma2k19), MIT,
  Copyright (c) 2018 comma.ai. Keep this credit with the demo video.

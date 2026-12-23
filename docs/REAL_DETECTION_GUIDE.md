# Real detection: how to run, test and train

## The one idea to remember

**Flying does not teach YOLO.** The model file never changes during a mission.

| Job | What it needs | Tool |
|---|---|---|
| Learn | thousands of *labelled pictures* | `capture_sim_dataset.py`, `prepare_aerial_dataset.py`, `train_aerial.py` |
| Test | survivors in *unknown* places on every run | `randomize_survivors.py`, `score_mission.py` |

Random positions in `config.json` make the **test** honest. They do not train anything.
Only the world builder, the photo tool and the scorer may read those positions.

## A. Run a mission with real detection

    cd ~/nidar_rescueswarm
    source /opt/ros/jazzy/setup.bash
    cd ros2_ws && colcon build --packages-select nidar_vision && cd ..
    ./run_nidar_demo.sh                       # new random layout, real YOLO, score at the end
    SURVIVOR_SEED=42 ./run_nidar_demo.sh      # replay one layout to debug a failure
    RANDOM_SURVIVORS=0 ./run_nidar_demo.sh    # keep the positions already in config.json

Check `simulation/logs/vision.log`. It must say `REAL YOLO detector`. The number that matters is
`ms each`: below 200 is good. If it is above 500, set `imgsz: 960` in `yolo_sim.yaml`.

`DETECTOR=ssd` still shows simulator answers. Use it only to check geometry, never for results.

## B. Train

1. **Simulator photos** (laptop, no flying, no PX4):

       source /opt/ros/jazzy/setup.bash
       python3 training/capture_sim_dataset.py --out /tmp/look --images 8 --preview     # LOOK at /tmp/look/preview
       python3 training/capture_sim_dataset.py --out datasets/sim_aerial --images 3000

2. **Train on Kaggle** with `training/kaggle_train_aerial.ipynb`. It adds the VisDrone real drone photos itself.
   Push this code to GitHub first, because the notebook clones your repository.
3. Put the new `person_best.pt` in `models/nidar_aerial/`.
4. Fly 10 different seeds and write down every score. Judge a model by the 10-run average, never by its best run.

## C. Your own photos (this decides the competition)

Simulator people wear three outfits and stand on painted ground. That is enough to test code, not to win.

1. Use **your IMX477 with the 6 mm lens**, tilted 15 degrees, from 20 to 30 m. Until the drone flies, use a roof.
2. Take 500 or more pictures. Teammates standing, sitting, lying, waving; light, dark and bright clothes;
   grass, mud, concrete, near water; morning, noon, evening. Include a dummy, because the rulebook allows dummies.
3. About 1 picture in 5 should have **no person**: bags, sheets, tyres, dogs, shadows. Give it an empty `.txt`.
4. Label with CVAT or Label Studio, export as YOLO, save in `datasets/own_flight/`.
5. Keep **one whole day or place** only for `val`. Pictures of the same scene in both train and val give fake good scores.

## D. When to trust it

| Gate | Pass mark (our choice) |
|---|---|
| Simulator, 10 random seeds | 9 of 10 found on average, at most 1 false alarm per run |
| Your own unseen photos at 25 m | recall 0.90, precision 0.90 |
| Real flight, `vision_release_enabled: false` | detections and geotags correct, nothing dropped |
| Real flight with drops | only after all of the above |

## E. On the Jetson

Export on the Jetson itself, then point `yolo_hardware.yaml` to the `.engine` file:

    yolo export model=models/nidar_aerial/person_best.pt format=engine imgsz=960,1280 half=True

Warning: `mission.py` arms and flies the drone by itself, just like `search_pattern_node`. It is written for the
simulator. On the bench run **only** `yolo_person_node`, with the propellers off.

## F. Where we are (measured 22 Dec 2026)

| Test, image size 1280, confidence 0.25 | Old model | `nidar_aerial` starter |
|---|---|---|
| People found in unseen simulator pictures at 23-27 m | 54% | 95% |
| People found in 80 real VisDrone drone photos | 18% | 23% |

The starter model learned from only 1,600 tiles for 5 rounds on a CPU. It is good enough to test the mission in the
simulator. It is **not** good enough for a real flight: do sections B and C first.

Known gaps still open in `mission.py`:

* Kits are fixed at 5 per drone. If 7 survivors are in one zone, 2 get no kit even when the other drone has spares.
* The drone releases the kit directly above the person. Real people may be used, so agree a safe offset with the organisers.
* The search field size is fixed in the code, but NIDAR gives the boundary file only during setup.
* The simulated kit is a cylinder; the rulebook kit is a 20 x 10 x 5 cm box of 200 g.

# Autonomous Navigation and Obstacle Avoidance on Duckietown Platform

## Context

The goal was to build an **obstacle avoidance system** for a **Duckiebot** (a small autonomous robot from the [Duckietown](https://www.duckietown.org/) platform).

The idea is simple: the robot drives around, and when it sees a duckie (a rubber duck used as an obstacle) on the road, it has to detect it and steer away to avoid a collision all in real time.

To achieve this, I combined two approaches:
- **YOLOv5 Nano** for detecting duckies from the robot's camera
- **Braitenberg vehicle** logic to decide how the robot should react and steer away

The whole system runs on the Duckiebot using **ROS** and is containerized with **Docker** through the Duckietown infrastructure.

## How it works

When the robot's camera captures an image, the system:
1. Runs **YOLO** to detect if there's a duckie in the frame
2. Checks if the duckie is **close enough** to be a threat (in the bottom half of the image)
3. If yes → generates a mask and uses **Braitenberg connections** to compute avoidance commands
4. If no → the robot just keeps cruising straight

## Technical details

I documented the entire pipeline step by step in **4 Jupyter notebooks** inside the `duckie_avoidance_notebooks/` folder:

| # | Notebook | What it covers |
|---|----------|----------------|
| 01 | Introduction & Architecture | Overview of the platform and the system design |
| 02 | YOLO Detection | How the object detection works |
| 03 | Mask Generation | How I create obstacle masks from detections |
| 04 | Braitenberg Fusion | How the avoidance controller is built |

👉 **If you want to understand how everything works in detail, I highly recommend checking out the notebooks — they explain the full process with code and visuals.**
## Contact

If you have any questions or want to discuss this project, feel free to reach out to me on LinkedIn:

📎 [My LinkedIn](www.linkedin.com/in/salma-saifi)

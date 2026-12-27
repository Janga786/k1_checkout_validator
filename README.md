# k1_checkout_validator: walk a Booster K1 to a cart

A ROS 2 Humble project for the **Booster K1 humanoid robot**. The head camera finds a
utility cart, the robot walks to it and stops about 1 m away, and it can then circle the
cart. Despite the repo name, nothing here validates a checkout.

Booster's own walking controller handles the balance and the steps. My code decides where
to walk and sends speed commands through the Booster SDK.

**What I built:** the cart detector service, the nodes that turn detections into commands
(`cart_locate`, `cart_track`, `cart_approach`), the bridge to the SDK
(`booster_bridge`), the launch files and scripts, and the offline tests. Fort Lewis
College, summer 2026 (advisor: Dr. Yiyan Li).

<p align="center">
<img src="docs/media/k1_robot.jpg" width="38%" alt="A small black and silver humanoid robot in a hallway, facing a volleyball on the floor">
</p>

*The robot, a Booster K1. The photo is not from a cart run.*

## What ran on the real robot

- **Worked on the robot:** the approach, the stop about 1 m from the cart, the orbit
  around it, and a QR code read on the cart. About 25 supervised live runs in summer 2026.
- **Not in this repo:** any log or video of those runs. I give no success rate.
- **Also not here:** the code that decoded the QR code. This repo covers detection,
  approach, stop and orbit.

## Try it without a robot

The bridge has a dry-run mode. It turns speed commands into a simulated position, and a
virtual cart replaces the camera. You need Docker:

```bash
docker run --rm -it -v "$PWD":/src:ro ros:humble-ros-base bash
```

Then, inside the container:

```bash
cp -r /src /ws && cd /ws
colcon build && source install/setup.bash
ros2 launch k1_qr_nav seek_cart_reactive.launch.py dry_run:=true fake_target:=true
```

After about 15 seconds the log says `REACHED standoff: 1.12 m`. The target is 1.0 m and
the tracker accepts anything within 0.12 m of it. Add `orbit:=true` to circle the virtual
cart. Stop it with Ctrl-C.

The dry run checks the logic only. It has no camera, no balance and no real walking.

## How it works

```
head camera
   | HTTP
cart_detect_server   finds cart boxes
   | HTTP, 8 Hz
cart_locate          direction, range
   | /cart_detection
cart_track           speed, turn 10 Hz
   | /cmd_vel, /head_cmd
booster_bridge       limits, 20 Hz
   | Booster SDK
K1 robot
```

- **`cart_detect_server.py`** runs YOLO-World in its own Python environment and serves the
  boxes over HTTP.
- **`cart_locate`** estimates distance from the height of the box. It stops publishing when
  the camera repeats the same picture for 1.5 s.
- **`cart_track`** waits until several detections agree, then walks to the cart. It steers by
  the live camera and uses the robot's own position estimate to cover short gaps. After 2 s
  without a detection it commands zero speed. `cart_approach` is a simpler version
  (`tracker:=servo`).
- **`booster_bridge`** is the only program that talks to the SDK. The robot will not walk
  until `/start_walking` arrives. It limits speed, and sends zero speed when commands are
  more than 0.5 s old. If the robot leaves walking mode by itself, the bridge stops
  commanding and does not stand it back up.

## Known safety gaps

Read these before running the code on a robot. They come from reading the code and from
running it against a stand-in for the SDK, not from the robot. None is fixed yet.

1. **A soft stop during start-up is lost.** In the 2 s between `/start_walking` and the
   first step, `/soft_stop` does not cancel the start, and the robot walks anyway.
   `/estop` does cancel it. ([code](src/k1_qr_nav/k1_qr_nav/booster_bridge.py#L299-L320))
2. **The speed limits let NaN through.** A "not a number" speed passes every limit and
   reaches the SDK. ([code](src/k1_qr_nav/k1_qr_nav/booster_bridge.py#L64-L65))
3. **Ctrl-C can skip the standing stop.** `ros2 launch` can interrupt the bridge a second
   time while it is still stopping the robot. ([code](src/k1_qr_nav/k1_qr_nav/booster_bridge.py#L443-L479))
4. **The e-stop can report success when it failed.** It logs "stopped & STANDING" without
   checking the SDK's answer. ([code](src/k1_qr_nav/k1_qr_nav/booster_bridge.py#L337-L341))
5. **The e-stop can be late.** One thread handles all commands, so an e-stop waits until a
   slow SDK call returns. ([code](src/k1_qr_nav/k1_qr_nav/booster_bridge.py#L471))
6. **The spin guard does not stop the robot.** It sends one zero command, resets its counter
   and turns again. ([code](src/k1_qr_nav/k1_qr_nav/cart_track.py#L229-L237))
7. **A wrong detection can steer the robot.** The filter for far-off detections protects the
   stored cart position, but the live direction has already been updated.
   ([code](src/k1_qr_nav/k1_qr_nav/cart_track.py#L140-L165))
8. **The frozen-camera check is skipped when the picture cannot be fetched.** If detections
   still arrive, the robot keeps walking. ([code](src/k1_qr_nav/k1_qr_nav/cart_locate.py#L110-L123))
9. **The mode watcher is silent when the robot stops answering.** It logs nothing and keeps
   the walking state. ([code](src/k1_qr_nav/k1_qr_nav/booster_bridge.py#L246-L252))
10. **An old start command can start a new bridge.** If the sender of `/start_walking` is
    still running, a bridge that starts later receives it and walks.
    ([code](src/k1_qr_nav/k1_qr_nav/booster_bridge.py#L138-L143))

## Run it on the robot

```bash
./go_cart.sh        # camera, detector and nodes; the robot will not walk yet
./walk.sh           # start walking to the cart, 0.20 m/s at most
./estop.sh          # ask the robot to stop and stay standing (see gaps 4 and 5)
```

- Keep a hand on the safety strap. The head can move before `walk.sh`.
- `go_cart.sh` first runs `nav_cleanup.sh`, which force-stops matching ROS processes on the
  computer. Do not run it next to other ROS work.
- The orbit is off by default. `./run_seek_cart_reactive.sh net:=eno1 orbit:=true` turns it
  on, at 0.10 m/s sideways.
- The scripts expect the original computer's folders (`/home/boosterk1/...`) and camera
  address. Change both for your setup.
- The camera script `bringup_camera.sh` is in
  [`k1-vlm-navigation`](https://github.com/Janga786/k1-vlm-navigation).

## Tests

No robot and no ROS needed:

```bash
python3 src/k1_qr_nav/test/test_cart_approach.py   # approach control law, 6 cases
python3 src/k1_qr_nav/test/test_cart_track.py      # stop when the cart is lost, 3 cases
```

The second file tests a copy of the tracker's logic, not the node itself. Nothing tests the
bridge yet.

## Limitations

- The reactive path has no obstacle avoidance.
- The orbit has no end. It circles until a person stops it.
- The speed in `/odom` is the commanded speed, not a measured one. The tracker uses only the position.
- Distance comes from one camera and an assumed cart height of 0.90 m, so a different cart
  gives a wrong distance.
- After a lost-cart stop, the robot walks again by itself when the cart comes back into view.

## Other files in this repo

The ROS package is `src/k1_qr_nav`. It started as a project to find a QR code or barcode,
so it also holds arm, Gazebo and Nav2 code that the cart path does not use.

- [`DEBUG_REPORT.md`](DEBUG_REPORT.md): audit of the earlier Nav2 version, and why I moved
  to the simpler controller.
- [`SEEK_CART.md`](SEEK_CART.md): the earlier Nav2 cart version.
- [`src/k1_qr_nav/SEEK_BARCODE.md`](src/k1_qr_nav/SEEK_BARCODE.md): the earlier barcode
  version.

## Credits

- [Booster Robotics](https://github.com/BoosterRobotics): the robot, its SDK and the walking
  controller. The SDK is not included here.
- YOLO-World, through the [Ultralytics](https://github.com/ultralytics/ultralytics) package.
  The package and the model file are not included here and have their own license.

## License

MIT for the code in this repo. See [`LICENSE`](LICENSE).

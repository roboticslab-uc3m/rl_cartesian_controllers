# rl_tiago_control

Custom controllers interfacing with TIAGo hardware.

## Dependencies

This project depends on the rl_cartesian_control_msgs package.

## Running in simulation

We recommend Docker. It is assumed that you have cloned this repository inside your current working directory. The following command includes additional elements to account for proper GPU and display forwarding.

```
xhost +local:docker && \
docker run -it \
        --network host \
        --ipc host \
        --gpus all \
        -e DISPLAY \
        -e QT_X11_NO_MITSHM=1 \
        -e NVIDIA_VISIBLE_DEVICES=all \
        -e NVIDIA_DRIVER_CAPABILITIES=all \
        -e __NV_PRIME_RENDER_OFFLOAD=1 \
        -e __GLX_VENDOR_LIBRARY_NAME=nvidia \
        -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
        -v ~/exchange:/home/user/exchange \
        -v $PWD/rl_tiago_control:~/roboticslab_ws/src/rl_tiago_control \
    palrobotics/public-simulation-humble-public:latest
```

Then (assuming you have run `colcon build --packages-select rl_tiago_control`):

```
ros2 launch rl_tiago_control tiago_dual_gazebo.launch arm:=right
```

Alternatively, use `arm:=left` or `arm:=both` to achieve the obvious result.

## Running on the real robot

Work in progress. Compare [roboticslab-uc3m/tiago_spnav_teleop](https://github.com/roboticslab-uc3m/tiago_spnav_teleop#running-on-the-real-robot).

## Important notes and post-demo actions

- Upon initialization, the robot will extend the requested arm. Make sure its path is free of obstacles.
- If you want to restore the default controllers after closing this application, run `ros2 run rl_tiago_control stop_tiago.py`. Append `--arm left`, `--arm right` or `--arm both` correspondingly if using TIAGo++.

## See also

- [roboticslab-uc3m/tiago_spnav_teleop](https://github.com/roboticslab-uc3m/tiago_spnav_teleop)
- [roboticslab-uc3m/tiago_telepresence_controllers](https://github.com/roboticslab-uc3m/tiago_telepresence_controllers)

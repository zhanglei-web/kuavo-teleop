cd /home/lab/kuavo-ros-opensource
sudo su
source devel/setup.bash
cd /home/lab/kuavo-ros-opensource/src/kuavo_vr/robot_contorl
#启动VR
python3 arm_cli.py \
  vr \
  --left-topic /vr/left_wrist \
  --right-topic /vr/right_wrist \
  --left-gripper-topic /vr/left_gripper \
  --right-gripper-topic /vr/right_gripper \
  --gripper-msg-type float32 \
  --control-hz 30 \
  --smooth-alpha 0.35 \
  --gripper-hz 1 \
  --gripper-deadband 1 \
  --restore-arm-mode 1 \
  --restore-gripper-value 0

手动恢复初始状态：

```bash
python3 arm_cli.py restore
```



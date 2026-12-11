# ROS2環境

## 環境設定

シミュレーションPCと制御PCの構成は以下のとおり
```text
$HOME/
├── whill_sim_env.bash
├── .config/
│   └── cyclonedds/
│       └── whill_local.xml
└── .bashrc
```

Cyclone DDSのインストール
```bash
sudo apt update
sudo apt install ros-humble-rmw-cyclonedds-cpp
```

Cyclone DDSの設定ファイル作成
```bash
mkdir -p ~/.config/cyclonedds
nano ~/.config/cyclonedds/tailscale.xml
```

`whill_local.xml`
```xml
<?xml version="1.0"?>

<CycloneDDS xmlns="https://cdds.io/config">
  <Domain Id="any">
    <General>
      <Interfaces>
        <NetworkInterface name="enp4s0"/>
      </Interfaces>
      <AllowMulticast>true</AllowMulticast>
    </General>
  </Domain>
</CycloneDDS>
```

`whill_sim_env.bash`
```bash
#!/bin/bash

# ROS 2 and workspace
source /opt/ros/humble/setup.bash
source "/path/to/your_workspace/install/setup.bash"

# ROS 2 communication
export ROS_DOMAIN_ID=43
export ROS_LOCALHOST_ONLY=0
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI="file://$HOME/.config/cyclonedds/whill_local.xml"

echo "WHILL simulation environment loaded."
echo "ROS_DOMAIN_ID=$ROS_DOMAIN_ID"
echo "RMW_IMPLEMENTATION=$RMW_IMPLEMENTATION"
echo "CYCLONEDDS_URI=$CYCLONEDDS_URI"
```

## 起動方法

シミュレーションPC
```bash
source ~/whill_sim_env.bash
ros2 launch whill_gazebo whill_simulation.launch.py
```

制御PC
```bash
source ~/whill_sim_env.bash
ros2 topic list
```

DDSの設定した直後は，既存のROSノードを終了した上でDaemonを再起動
```bash
ros2 daemon stop
ros2 daemon start
```
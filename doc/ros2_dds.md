# シミュレーションPCと制御PCの接続


## Tailscaleの設定
両PCでTailscaleを使用できる状態にしておく

Tailscale IPの確認
```bash
tailscale status
```

接続確認
```bash
tailscale ping 100.*.*.*

ping -c 10 100.*.*.*
```

## ROS2のDDS設定

ROS2 Humbleの標準ミドルウェアは`Fast DDS`であるが，
通信相手を明示的にしていしやすい`Cyclone DDS`を採用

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
以下の内容を記述
```xml
<?xml version="1.0"?>

<CycloneDDS xmlns="https://cdds.io/config">

  <Domain Id="any">

    <General>
      <Interfaces>
        <NetworkInterface name="tailscale0"/>
      </Interfaces>

      <AllowMulticast>false</AllowMulticast>
    </General>

    <Discovery>
      <ParticipantIndex>auto</ParticipantIndex>
      <MaxAutoParticipantIndex>99</MaxAutoParticipantIndex>

      <Peers>
        <Peer Address="100.88.139.21"/>
        <Peer Address="100.114.192.32"/>
        <Peer Address="100.90.215.102"/>
      </Peers>
    </Discovery>

  </Domain>

</CycloneDDS>
```
- `NetworkInterface` Tailscaleの通信インターフェースを指定
- `AllowMulticast` マルチキャスト通信を無効化
- `ParticipantIndex` DDS参加者のインデックスを自動割当
- `MaxAutoParticipantIndex` 自動割り当て可能な最大インデックス
- `Peers` 通信相手の探索先を明示的に指定

ROS2環境変数の設定
```bash
export ROS_DOMAIN_ID=43
export ROS_LOCALHOST_ONLY=0
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI=file://$HOME/.config/cyclonedds/tailscale.xml
```



# BT-982G1 GNSS/RTK 原语

把 Unicore BT-982G1（UM982 协议）双天线接收机接入 Robonix。原语独占一个串口，
解析 NMEA GGA/RMC/VTG/GST 与双天线 THS/TRA，可选通过 NTRIP 注入 RTCM 差分改正，
发布标准 `robonix/primitive/gnss/fix`、`robonix/primitive/gnss/rtk_status`
（规范 `gnss/msg/GnssStatus`，同内容另发 JSON 镜像供旧消费方过渡），以及
`robonix/primitive/gnss/velocity`（默认 RMC 地速，可选 RTK 固定解位置差，ENU）。
NMEA/NTRIP 逻辑取自本仓库原有的 `scripts/rtk_imu/{rover_status,ntrip_client}.py`
台架脚本，去掉了 IMU 串口、网页仪表盘和 CSV 记录。

## 与室外服务的关系

- `service-map-outdoor-rbnx`（`outdoor_mapping`）通过 `gnss_provider_id` 显式选择
  本实例，消费 `fix` 与 `rtk_status`；它要求 `receiver_quality ∈ {2,4,5}`
  且两个龄期不超过其 `input_timeout_s`（默认 2 s）。注意：该服务当前仍按
  `std_msgs/String` JSON 解析状态，**部署本版本后需改订阅 `legacy_status_topic`
  （默认 `/gps/rtk_status_json`）或迁移到 typed 解析**。
- `service-navigation-outdoor-rbnx`（`outdoor_execution`）**不直接消费 GNSS**。
  它需要独立定位服务提供 `robonix/service/localization/{odom,status}`；本原语
  不能替代该服务，也不能单独满足导航执行的生命周期依赖。
- `service-localization-outdoor-rbnx` 消费 GNSS 的 `fix`、`rtk_status`、
  `velocity` 与 WIT IMU 的五条原语契约。它当前也按 JSON String 解析
  `rtk_status`，部署本版本后需在配置里 `topic_remap.rtk_status` 指向
  `/gps/rtk_status_json`，或迁移到 typed 消息。本包补齐了该服务的 GNSS 输入，但定位
  服务仍要求显式 `origin`、IMU 安装/北向/质量确认，以及
  `velocity_accuracy_confirmed`/`velocity_accuracy_mps`——RMC 本身不带速度精度，
  原语不会伪造。位置协方差必须来自 GST；未启用或无有效 GST 时定位服务会拒绝。
  另需在接收机初始化命令中启用 `GNGST 1`（见下方部署示例）。
- 与 WIT IMU 原语互不冲突：WIT 使用 CP2102 串口和 9600 波特率，本接收机使用
  PL2303G 的 `/dev/rtk` 和 115200 波特率。

## 环境与构建

Linux、ROS 2（Humble 或更新）、rbnx/robonix-api；Python 可导入 `rclpy`、`serial`、
`grpc`。运行用户需有串口读写权限（通常加入 `dialout` 组）。`rtk_status` 使用
规范 `gnss/msg/GnssStatus`，构建时由 `rbnx codegen --ros2` 生成消息覆盖层并用
colcon 编译，因此构建机需要 ROS 2 开发环境和 colcon。

```bash
export PATH="$HOME/.cargo/bin:$PATH"
cd /path/to/primitive-bt982g1-gnss-rbnx
rbnx validate .
bash scripts/build.sh    # 生成 gnss 消息并 colcon build
```

`scripts/build.sh` 与 `start.sh` 使用 `ROS_SETUP` 指定的 setup.bash，或
`/opt/ros/$ROS_DISTRO/setup.bash`，否则依次尝试 jazzy/humble；`start.sh` 随后
source `rbnx-build/codegen/ros2_idl/install/setup.bash`，未构建时报错退出。
`RMW_IMPLEMENTATION`、`ROS_DOMAIN_ID`、Zenoh 配置由部署环境传入。
`BT982G1_PYTHON` 可指定可导入 ROS 2 及 Robonix 依赖的解释器，默认 `/usr/bin/python3`。

## 加入部署

```yaml
primitive:
  - name: bt982g1_gnss
    path: ../lite3/primitive-bt982g1-gnss-rbnx
    config:
      serial:
        port: /dev/rtk
        baud: 115200
        init_commands: ["MODE ROVER", "GNGGA 1", "GNRMC 1", "GNGST 1"]
      ntrip:
        enabled: true
        env_file: "~/.config/rtk_imu/ntrip.env"
      frame_id: gnss_link
      status_rate_hz: 2.0      # 配合 1 Hz NMEA；定位服务 sensor_timeout_s 建议 >= 2.0
      sentinel_timeout_s: 30.0
      require_fix: false       # 默认不要求当前有定位解；室外严格模式可设 true
      require_velocity: true   # 供定位服务使用时要求速度流
      velocity_source: auto    # 固定解用 GGA 位置差，否则回退 RMC
```

实例身份来自 `RBNX_INSTANCE_NAME`，默认 `bt982g1_gnss`，必须与
`outdoor_mapping.config.gnss_provider_id` 一致。

**接收机未连接时不要启用该条目。** ACTIVATE 默认等待串口打开并输出状态样本，
不需要当前有定位解（室内无星空也能激活）；`require_fix: true` 时还要求超时内收到
有效 NavSatFix。超时返回错误；Soma 把任一原语激活失败视为致命并中止整个 boot。
硬件拔掉期间应把整段 primitive 条目注释掉（空挂），恢复后取消注释并重启整栈。

## 配置

| 键 | 默认 | 说明 |
| --- | --- | --- |
| `serial.port` | `auto` | `auto` 先找 `/dev/rtk`，再按 USB VID/PID 唯一匹配；也可写绝对路径 |
| `serial.baud` | `115200` | 必须与接收机一致 |
| `serial.usb_vid` / `usb_pid` | `0x067B` / `0x23A3` | 仅 `port: auto` 使用，两项须同时给出 |
| `serial.init_commands` | `["MODE ROVER"]` | 每次打开串口后按 CRLF 发送；`[]` 表示不配置接收机。定位服务需要额外启用 `GNGGA 1`、`GNRMC 1`、`GNGST 1` |
| `ntrip.enabled` | `true` | 凭据不全时只跑单点，不阻塞激活 |
| `ntrip.env_file` | `~/.config/rtk_imu/ntrip.env` | NTRIP 凭据文件 |
| `ntrip.reconnect_s` | `10.0` | 断线重连间隔 |
| `ntrip.gga_interval_s` | `10.0` | VRS 挂载点的 GGA 上行周期 |
| `ntrip.correction_timeout_s` | `15.0` | 最近写入接收机的 RTCM 不超过该年龄时 `corrections_fresh=true` |
| `frame_id` | `gnss_link` | fix 的坐标系；本包不发布 TF |
| `status_rate_hz` | `1.0` | 状态发布频率，范围 (0,20] |
| `sentinel_timeout_s` | `30.0` | 激活时等待所需样本的上限 |
| `require_fix` | `false` | 为 `true` 时激活还要求收到有效 NavSatFix；室外严格部署可开启 |
| `require_velocity` | `false` | 为 `true` 时激活还要求收到有限 ENU 速度（同时强制 `require_fix: true`）；定位服务应设为 `true` |
| `velocity_source` | `rmc` | `rmc` 用接收机 RMC 地速；`position_diff` 用两条 RTK 固定解 GGA 的位置差（0.5–1.5 s 基线、目标 1.0 s），无基线则不发布、不回退；`auto` 优先位置差、固定解窗口外回退 RMC |
| `topics.fix` | `/gps/fix` | NavSatFix |
| `topics.rtk_status` | `/gps/rtk_status` | `gnss/msg/GnssStatus`（规范类型） |
| `topics.velocity` | `/gps/velocity` | TwistStamped（`gnss_enu`，x=东、y=北） |
| `legacy_status_topic` | `/gps/rtk_status_json` | 同一状态的 JSON `std_msgs/String` 镜像，供尚未迁移的消费方；空串关闭。不是契约端点 |

完整语义见 `CONTRACTS.md`。

## NTRIP

凭据只从 env 文件读取（避免出现在命令行与日志中）：

```bash
NTRIP_HOST=caster.example.com
NTRIP_PORT=2101
NTRIP_MOUNT=RTCM32_GGB
NTRIP_USER=account
NTRIP_PASS=secret
NTRIP_VERSION=2
NTRIP_TLS=0
NTRIP_PROXY=            # 例如 socks5://127.0.0.5:10808
NTRIP_HOST_HEADER=
```

也可用 `NTRIP_PASS_FILE=/path/to/pass` 代替 `NTRIP_PASS`。文件缺失或字段不全时
原语保持运行，`rtk_status.ntrip.state = disabled`，定位等级由接收机自身决定。
认证被拒时状态为 `auth-error`，每 30 s 重试；其他错误按 `reconnect_s` 重试。

## 硬件与串口

- 设备识别：`lsusb -d 067b:23a3`。若能看到设备但没有 `/dev/rtk`，需先安装
  PL2303G DKMS 驱动（见 `scripts/rover-package/`），然后重新登录使 `dialout` 组生效。
- `/dev/rtk` 是推荐路径；没有 udev 规则时可用 `auto` 按 USB ID 匹配，或填写
  `/dev/serial/by-id/...` 稳定路径。
- **串口独占**：激活前停止 `rover_status.py`、`rtk_imu_fusion.py`、`rtk_test.py`
  等占用同一串口的脚本。驱动打开端口后这些脚本无法再读取。
- 默认在每次打开串口时发送 `MODE ROVER`；若接收机已预先配置，可设
  `init_commands: []`，避免覆盖既有设置。

## 话题与生命周期

- `fix`：每条解析成功的 GGA 都发布——有效解填实坐标，无解发 `STATUS_NO_FIX` 与
  `NaN`；差分/RTK 质量置 `status.status = STATUS_GBAS_FIX`，其余有效解置
  `STATUS_FIX`。`altitude` 为 WGS 84 椭球高（GGA MSL + geoid separation）。
  收到同 UTC 的 GST 后，用接收机 sigma 的平方填充对角协方差并重发同一 header
  stamp；没有有效 GST 时保持 `COVARIANCE_TYPE_UNKNOWN`，绝不从 HDOP 推算。
- `rtk_status`：周期发布规范 `gnss/msg/GnssStatus`（至少 1 Hz，无解也发）：
  `state`（权威解状态）、`receiver_quality`（GGA 字段 6，仅诊断）、
  `fix_age_s`/`measurement_age_s`、`satellites`/`hdop`/`differential_age_s`、
  `utc_time`、`fix_stamp`/`fix_stamp_valid`、`position_covariance_source`、
  `link_state`/`link_error`、`correction_state`/`correction_age_s`/
  `corrections_fresh`、`velocity_age_s`，以及样本关联字段
  `velocity_stamp`/`velocity_stamp_valid`/`velocity_matches_fix`、
  `speed_accuracy_mps`、`solution_epoch_ms`/`solution_epoch_valid`。缺失值用
  NaN、`*_UNKNOWN` 常量与空串。样本关联字段是 2026-12 `outdoor-field-ready`
  消息修订新增的，消息存在时才赋值（`hasattr` 兼容早先 18 字段版本）；速度
  精度无接收机来源恒为 NaN，历元毫秒由 GGA UTC 展开跨日回卷。同一状态以
  JSON 发到 `legacy_status_topic`（默认
  `/gps/rtk_status_json`），字段为旧版超集（含 G70 兼容名与双天线航向诊断），
  尚未迁移的消费方可订阅该话题。`fix_stamp` 与最近一次 `fix`（含
  `STATUS_NO_FIX` 样本）的 header stamp 精确一致；JSON 的 `velocity.stamp_s`
  与 `/gps/velocity` 的 header stamp 精确一致，供定位服务按时间戳关联。
- `velocity`：`header.frame_id = gnss_enu`，`linear.x = 东速`、`linear.y = 北速`
  （m/s）。默认来自校验通过的 RMC 地速/真航迹，相同 UTC 的重复 RMC 不刷新测量
  时间；`velocity_source: position_diff`/`auto` 下可由两条 RTK 固定解 GGA 的位置差
  给出（`rtk_status.velocity.source = POSITION_DIFF`），无合格基线时不发布或回退。
  两种来源都不提供虚假精度；VTG 只更新状态 JSON 中的诊断速度。
- ACTIVATE 期间原语订阅自己发布的 fix/typed status（以及 `require_velocity=true`
  时的 velocity）话题：默认只要求状态样本的 `link_state=LINK_UP`（室内无星空也
  能激活）；`require_fix=true` 时还要求 `measurement_age_s` 有限并收到有效 fix。
  样本不齐则返回错误并清理串口与线程。
- DEACTIVATE/SHUTDOWN 停止 NTRIP 客户端、接收线程和状态线程，关闭串口与 rclpy
  context。
- 不发布 TF、odom 或独立航向能力。

## 测试

```bash
cd /path/to/primitive-bt982g1-gnss-rbnx
PYTHONPATH=. python3 -m pytest tests -q
```

单元测试覆盖 NMEA 校验和/坐标/各语句解析、配置校验、NTRIP 凭据与代理解析；
不需要接收机或 ROS。实机验证需要连接接收机、天线和（可选）NTRIP 网络，检查
`ros2 topic echo /gps/fix --once` 与 `/gps/rtk_status` 的等级和龄期。

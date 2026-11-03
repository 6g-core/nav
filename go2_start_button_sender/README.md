# GO2 手柄演示控制

2026-09-21 修复：上一条手柄消息已确认全部松开时，空闲消息间隔超过500ms不会再吞掉下一次按键；动作执行期间已观察到松键，也允许完成后直接重新按键。持续按住期间断流、组合键和忙时按住不松开的情况仍需重新松开，不会排队补发动作。

当前版本已移除人工模式、接管请求和长按↓解锁。动作成功完成后，松开按键即可继续发送下一个动作；不需要解除锁定。

监听 ROS 2 `/wirelesscontroller` 的 `WirelessController.keys`。只识别单独按钮，组合键会清除点击状态；启动、动作期间、组合键或超过 500ms 的消息中断后，需要先全部松开再操作。

| 按键 | 行为 | 接口 |
|---|---|---|
| 方向键 ↑ 双击 | 记录起点，向前约 0.8m | 导航 `/mock-move-mobile` |
| 方向键 ↓ 双击 | 返回已记录起点，位置容差 0.1m | 导航 `/mock-back-original` |
| START 双击 | 直接执行白色玩具兔抓取配置 | 机械臂 `/api/v1/exec` |
| 方向键 ← 双击 | 执行 `d1_pose0.json` 收臂姿态 | 机械臂 `/api/v1/exec` |

双击窗口从第一次松开到第二次按下计算，默认 500ms。单击不触发动作；长按四个方向键均不触发动作。长按 START 不触发动作。使用单调时钟，不受 ROS 仿真时间暂停影响。方向键是十字键，不是摇杆。

抓取统一使用 START 双击，发送 `{"target":"white toy rabbit"}`，执行原来的抓取配置。左方向键双击收臂，右方向键不绑定动作。抓取与移动、收臂共用忙闲保护，不会把操作排队到前一个动作结束后执行。

实际轨迹由机械臂服务器配置决定；此按键不自动搜索或识别目标，也不执行沙箱视觉微调。

## 部署

### 登录机器狗与目录位置

以下路径和 SSH 入口来自现场记录《机器狗手柄start按键给外部发消息.txt》，使用前确认当前设备映射；它们不是程序里的固定地址。

| 方式 | 现场记录的命令 | 说明 |
|---|---|---|
| 转发入口之一 | `ssh -p 40032 unitree@10.60.0.66` | 确认该 IP/端口仍转发到目标机器狗 |
| 另一个历史入口 | `ssh -p 40032 unitree@10.60.0.3` | 与上一条二选一，不代表两条都可用 |
| 网线直连 | `ssh unitree@192.168.123.18` | 需先按现场网段配置电脑网卡；原记录使用电脑地址 `192.168.123.1` |

SSH 在电脑终端执行；下面的 `source`、`colcon`、`ros2` 和日志命令均在登录后的机器狗 Linux 终端执行。使用现场凭据登录。

现场 ROS 工作空间为 `~/unitree/nav`，对应源码布局：

```text
~/unitree/nav/
  src/
    go2_start_button_sender/
      package.xml
      setup.py
      go2_start_button_sender/
        __init__.py
        start_button_node.py
        button_actions.py
    nav/
      package.xml
      launch/nav_stubbing_enhanced_planB.launch.py
      nav_stubbing/nav_stubbing_enhanced_planB.py
  install/
```

本仓库的 `nav/go2_start_button_sender/` 对应上述 `src/go2_start_button_sender/`，本仓库的 `nav/nav/` 对应上述 `src/nav/`。更新时保留现场其他文件及定制配置，合并本次修改。**不能只复制 `start_button_node.py`：还需要新增的 `button_actions.py`、新版导航实现、launch 和包依赖。**

当前功能包已经存在，无需再次运行 `ros2 pkg create`，也不需要按旧说明清空 `setup.py` 或整个 launch 文件。

### 加载环境、编译与验证安装

必须同时更新 `go2_start_button_sender` 和 `nav` 两个包：新节点依赖导航状态接口，不会退回向旧导航盲发动作。先在已配置 ROS 2 和依赖的工作空间编译（从包含这两个源码包的工作空间根目录运行）：

```bash
source /opt/ros/foxy/setup.bash
cd ~/unitree/nav
source install/setup.bash
colcon build --packages-select nav go2_start_button_sender --symlink-install
source install/setup.bash
```

上例沿用现场记录的 ROS 2 Foxy；若现场安装其他版本，将 `foxy` 改成实际版本。已有工作空间先加载 `install/setup.bash`，以找到 `unitree_go` 等依赖。首次没有 install 时需先按原机器狗部署方式加载提供这些依赖的工作空间，不能直接忽略缺包错误。

每次新开终端，都需要加载 ROS 基础环境和工作空间环境。编译失败时先处理错误，避免继续启动旧的 install 产物。

检查依赖、可执行入口和实际安装位置：

```bash
grep -n 'unitree_go' ~/unitree/nav/src/go2_start_button_sender/package.xml
ros2 interface show unitree_go/msg/WirelessController
ros2 pkg executables go2_start_button_sender
ros2 pkg prefix nav
ros2 pkg prefix go2_start_button_sender
grep -n 'start_button_sender\|button_arm_base_url' \
  ~/unitree/nav/install/nav/share/nav/launch/nav_stubbing_enhanced_planB.launch.py
```

应能看到 `start_button_node` 入口，两个包的 prefix 应指向本次编译的工作空间；若不是，检查终端 source 顺序。安装路径示例基于默认隔离安装布局，若使用 `--merge-install`，以 `ros2 pkg prefix nav` 的结果定位。

### 启动方式（二选一）

原导航 launch 已包含手柄节点，无需再启动第二个实例：

```bash
ros2 launch nav nav_stubbing_enhanced_planB.launch.py
```

覆盖机器狗实际可达的机械臂入口：

```bash
ros2 launch nav nav_stubbing_enhanced_planB.launch.py \
  button_arm_base_url:=http://192.168.123.100:18891 \
  button_nav_base_url:=http://127.0.0.1:10088
```

导航已经单独启动、没有另一个手柄节点时，也可单独运行：

```bash
ros2 run go2_start_button_sender start_button_node --ros-args \
  -p arm_base_url:=http://192.168.123.100:18891 \
  -p nav_base_url:=http://127.0.0.1:10088
```

机械臂默认地址保留原机器狗侧 `192.168.123.100:18891`，不自动改成电脑侧手机局域网 IP。按实际路由覆盖即可。导航默认直连本机 10088；`dog/main.py` 的转发层尚未转发新状态接口，因此不要直接将此地址换成 dog 网关。

### 更新代码与现场自启动服务

现场记录中的部署入口是：

```bash
cd /home/aicor/compute_network/sandbox-demo
./start_dog_services.sh --kill
```

这一步会停止脚本管理的服务，属于维护操作；先结束演示并确认设备动作停止。如果现场由 systemd 等管理器自动拉起，还需按现场管理方式停止对应服务，避免停后立即重启。仓库中也有 `dog/start_dog_services_vivo.sh`，实际使用哪个入口及路径，以现场部署为准。

随后更新源码，按上节重新编译两个包。可前台 launch 验证，退出前台实例后再恢复现场原有启动方式：

```bash
cd /home/aicor/compute_network/sandbox-demo
./start_dog_services.sh
```

当前仓库启动脚本通过 `NAV_DIR`、`NAV_SETUP`、`NAV_LAUNCH_PACKAGE`、`NAV_LAUNCH_FILE` 定位并启动导航 launch；默认工作空间 `/home/unitree/unitree/nav`，launch 为 `nav_stubbing_enhanced_planB.launch.py`。手柄节点随该 launch 一起启动。

不要同时运行服务启动器、前台同一 launch 和独立手柄节点。仅新增 launch 节点并不自动创建操作系统开机自启动；只有现场原有服务确实配置为开机拉起，重启机器狗后它才会跟随启动。

启动器目前没有传递 `button_arm_base_url` 等新增 launch 参数的入口。需要自启动使用非默认值时，应在现场启动命令中补充参数或维护 launch 默认值；单次 `ros2 run --ros-args` 的覆盖不会自动保存到下次自启动。

### 查看日志和只读状态

现场记录的日志路径：

```bash
tail -f /home/aicor/compute_network/sandbox-demo/.dog-services/logs/nav.log
```

如果该文件不存在，检查实际启动脚本位置、`DOG_SERVICE_STATE_DIR` 和 `DOG_LOG_DIR`。仓库默认日志在启动脚本目录下 `.dog-services/logs/nav.log`；前台 launch 时也可直接看终端输出。

在机器狗终端只读检查节点、按键消息和导航状态：

```bash
ros2 node list
ros2 node info /start_button_sender
ros2 topic info /wirelesscontroller
ros2 topic echo /wirelesscontroller
```

`echo` 持续输出，按 Ctrl+C 结束。**需要观察按键而不触发本节点动作时，先停止手柄节点；仅 echo 本身不会屏蔽已运行控制器或固件对按键的响应。**

```bash
curl --noproxy '*' -sS --max-time 5 http://127.0.0.1:10088/api/motion/status
```

预期返回 `guarded_wait_supported=true`；移动前还需 `busy=false`、`pose_ready=true`。404 通常表示仍运行旧版导航或访问了错误服务。可结合日志检查是否有“导航状态接口不可用”“定位未就绪”“请求被拒绝”或“动作结果不确定”等信息。

旧记录中的 `test_server.py` 不在本功能包中，不能作为当前部署必备步骤。若自建模拟接收端，需要同时实现导航状态查询及相应 HTTP 返回格式；仅打印收到 POST 的旧接收器无法通过新节点的前置检查。无设备时优先使用本文的离线测试。

## ROS 参数

| 参数 | 默认值 |
|---|---|
| `nav_base_url` | `http://127.0.0.1:10088` |
| `arm_base_url` | `http://192.168.123.100:18891` |
| `retract_pose` | `/home/ubuntu/marm_demo_auto/src/control/d1_pose0.json` |
| `double_click_window` | `0.5` 秒 |
| `long_press_duration` | `2.0` 秒 |
| `controller_stale_after` | `0.5` 秒 |
| `request_timeout` | `180.0` 秒 |

参数在启动时读取。本节点不读取 Windows 演示脚本的 `demo_config.json`。

## 互斥、状态与失败处理

- 按键回调仅识别手势，HTTP 在单个后台线程执行。同一节点不会排队执行连按动作；忙时直接忽略，结束后需松开再按。
- 前进/返回前读取导航 `GET /api/motion/status`。导航有任务时不发送新的移动请求。抓取和收臂直接请求机械臂，不依赖导航或 dog-ctrl 的接管接口。导航入队时还会原子检查忙闲和起点条件，避免两次移动同时通过检查。
- 新移动请求带 `{"guarded_wait":true}`。导航在动作完成后返回 `OK`，不再把“成功入队”当作“运动完成”。原有不带该字段的 HTTP 调用保留异步入队行为。
- 未收到定位或定位超过 2 秒未更新时拒绝新移动；受保护移动期间失去定位、超过 60 秒时会退出并调用 `stop_move()`。这不是独立硬件急停或完整避障机制。
- 返回前必须已有起点且未回到该位置。未返程前再次前进会被拒绝，防止覆盖起点；外部流程通过同一导航服务自动返程完成后，也会拒绝再次返回。
- 返程只保证尝试回到位置，未新增恢复原朝向的功能。定位/进程重启会影响起点有效性，不能保证跨重启返程。
- 400/403/404/405/409/422/423 会记录拒绝；动作发送后网络超时、5xx、`ok=false` 或非预期成功响应会锁定本节点后续动作，不自动重试。现场确认设备停止、排除原因后再重启手柄节点。关闭节点不会撤销已发送动作。
- START 直接抓取请求不经过沙箱，不包含视觉搜索、沙箱微调、自动返程或前端阶段更新。收臂保留原请求的 `input/debug/log`，不擅自覆盖机械臂服务的其他配置。

## 离线验证与现场核对

`test/test_button_actions.py` 使用 unittest、模拟 ROS 消息和 HTTP 返回；不连接任何真实设备。导航测试使用模拟运动函数及本机 HTTP 服务。功能测试不需要 ROS 安装，导航集成测试需要 numpy。

从包含 `nav` 和 `go2_start_button_sender` 两个包的仓库目录运行：

```bash
python3 -B -m unittest discover -s go2_start_button_sender/test -p test_button_actions.py -v
```

未安装 numpy 时导航集成测试会显示 skipped，不代表实机导航已验证。真实 ROS 2 构建、遥控器位掩码、设备固件冲突和实际运动距离需部署后验证。



## 移除人工模式后的行为

不再拦截眼镜迟到的自动请求，请避免眼镜与手柄同时控制。服务执行期间的忙闲互斥、不排队以及动作结果不确定时停止后续指令的保护仍保留。正常成功动作完成后可连续操作，无需解锁。

前进仍保留起点保护：尚未返回时不重复前进覆盖起点。双击↓只返回起点，长按↓不再有功能。

更新安装后需重启相关服务才能清除旧进程中的人工状态。保留现场导航0.6米、速度和机械臂别名配置；微调仍使用18891网关和回环debug监听。

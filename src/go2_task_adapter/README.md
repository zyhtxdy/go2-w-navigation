# Go2W 网页任务接入

这是新增的独立入口，连接 `dog-task-api` 的原版网页和任务后端。参考 CESTC 的公共契约、异步操作、地图身份和独立撤权结构；不引入它的网关、定位或规划算法。

原来的 `odom_fusion.launch.py`、`real_nav2.launch.py`、`offline_nav.launch.py` 和导航参数源文件没有改动。不启动本包，就继续按原来的方法用 RViz 测试。

## 当前能做什么

本版针对**已经加载的离线地图导航**，一套启动配置对应一张地图。公共服务端继续负责分段、停靠计时、作业等待、任务状态和网页心跳。适配器负责实际观测与执行。

| 功能 | 接法 |
|---|---|
| 网页地图 | 校验本组地形 CSV 和数据库摘要，导出 PNG 与公共地图索引到运行目录；不写回原地图 |
| 实时展示 | 独立只读进程把实时点云、局部致命障碍和局部膨胀代价转到地图系，通过原版网页显示接口提供 |
| 机器人位置 | `map → base_link`，检查 TF 时戳；网页坐标不是 `/odom` 的坐标 |
| 真机电量 | 从 `/lf/lowstate` 读取 BMS 电量，超过 3 秒无反馈或数值无效时显示未知；公共服务端提供低电量提醒 |
| 导航故障 | 关联当前 Nav2 目标及规划、地形检查和控制日志，在任务卡片与暂停原因中显示可确认的诊断 |
| 准备 | 检查已加载地图身份、定位 ready、Nav2 服务、里程计停稳和独立输出进程；不站起、不重启导航 |
| 单点／多站任务 | 异步调用 `/navigate_to_pose`，按顺序执行；经过站目前也逐点到达，不保证不停顿穿行 |
| 停靠／作业 | 停靠计时和继续由公共后端处理；作业到达还核定位读数 ≤5 cm、≤1° 和新鲜停稳证据 |
| 暂停／取消 | 撤销本适配器全部排队／在途目标，等待取消结果、本体反馈停稳、输出静默 |
| 网页方向键 | 复用公共网页的 SDK 按住／松手逻辑；请求先送 `/go2/task/manual_request`，由本组独立进程核控制权再转发 |
| 接管／交回 | 取消自主目标、停稳后交给网页；交回先停网页输出并确认停稳，不自动继续旧任务 |
| 站起／趴下 | 根据 `/lf/sportmodestate` 模式逐步执行，读取新反馈确认完成；趴下先确认锁定站高 |
| 实体遥控器 | `/wirelesscontroller` 有摇杆或按键输入时立即让权，网页和自主输出连 StopMove 都不再补发 |
| 限速 | 任务期望线速度上限不超过准备值；沿用本组已有线速度和角速度补偿 |
| 断连保护 | 公共服务端租约 1 s；适配器到独立输出进程租约 0.4 s，使用本机单调时钟、序号和进程身份 |

**明确未接入**：网页禁行／可通行区、自主倒车、位置种子、只等待不绕行策略。网页人工遥控可以前后移动和转向；这不改变原导航禁止自主倒车的参数。

网页遥控使用原始 SDK 速度，不叠加自主导航的速度补偿。物理输出仍由同一个任务独立进程发送，网页代理不创建 `/api/sport/request` 发布者。`physical_commands=false` 时，遥控和姿态动作也仅生成预览，不发送真实请求。

姿态操作单独确认完成：新鲜本体模式与角速度需连续稳定至少 0.4 秒，并确认运动输出静默。模式 5（趴下）时本体平移速度估计可能不归零，因此从趴下恢复站立不再被该速度拦住；站立状态开始趴下之前仍要求严格停稳。姿态证据只用于站起／趴下，不代替导航停车、到点、准备和控制权交接的停稳证据。遥控器接管、急停、反馈过期及租约过期仍会阻止后续动作。

地图列表只有启动指定的地图。更换地图需要重启这套任务入口并更改两个地图目录。地图底图是二维展示和目标内容预检，路径是否可行仍由现有地形 A* 与 MPPI 决定。

## 依赖与编译

需要 ROS 2 Humble、本工作空间已有包，以及外部公共仓 `dog-task-api`。公共仓保持独立，不复制到本包、不修改其对外协议。

```bash
cd ~/go2-w_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
colcon build --packages-select go2_task_adapter
source install/setup.bash
export DOG_TASK_API_ROOT="$HOME/下载/dog-task-api-main"
```

`DOG_TASK_API_ROOT` 应包含 `server/adapter/contract.py`。上 NX 后要按实际部署路径设置，不能照抄笔记本路径。

## 本机先接录包导航

这套网页不再启动假狗，而是连接本包适配器。所有相关终端显式用同一隔离域，例如：

```bash
source /opt/ros/humble/setup.bash
source ~/go2-w_ws/install/setup.bash
export ROS_DOMAIN_ID=117
export ROS_LOCALHOST_ONLY=1
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI="file://$HOME/go2-w_ws/config/network/cyclonedds_local_replay.xml"
unset ROS_DISCOVERY_SERVER FASTRTPS_DEFAULT_PROFILES_FILE FASTDDS_DEFAULT_PROFILES_FILE
export DOG_TASK_API_ROOT="$HOME/下载/dog-task-api-main"
# 在自己的终端输入本次本机测试凭证，两处由同一 launch 继承；不要把部署凭证写入仓库。
read -rsp '本机任务接口凭证：' DOG_CTRL_TOKEN; echo
export DOG_CTRL_TOKEN
```

这段本机回放环境在每个相关终端都要执行。`cyclonedds_local_replay.xml` 仅使用本机回环和单播发现，
把自动 participant 索引上限从本机安装版本默认的 9 扩到 100，以容纳完整 Nav2 和网页进程。
否则可能出现部分节点能起、其他节点报 `Failed to find a free participant index`，继而 `failed to create domain`。
这份配置不用于 NX 或跨机 ROS 通信；也不要与显式覆盖为 Fast DDS 的 `replay_planning.launch.py` 混用。

先按现有回放步骤启动传感器回放、建图里程计及离线地图导航，必须用 `use_sim_time:=true`、`start_cmd_vel_bridge:=false`。本包第一版不替换这些已有回放命令。

随后新终端用上面相同环境，启动任务接口，附加到已经在运行的离线导航：

```bash
ros2 launch go2_task_adapter task_api.launch.py \
  database:=$HOME/go2-w_ws/maps/lab_v1_database \
  map_directory:=$HOME/go2-w_ws/maps/lab_v1_navigation_guarded_20261026 \
  use_sim_time:=true start_navigation:=false physical_commands:=false
```

浏览器打开 `http://127.0.0.1:18291`，填写操作人 → 在线 → 准备 → 编排停靠点 → 下发。原来运行的假狗与网页代理若占用了 18090／18291，需要先在它们各自终端按 Ctrl+C。

注意：**录包只提供预先录好的运动，不会因为网页发出目标而改变机器狗轨迹。** 回放可以检查地图、位置、目标是否进入 Nav2 及规划结果，不能验证机器人执行新路线或实际到点。软件闭环测试见本包 `test/`，真机执行需要另测。

普通途经站和停车站沿用原导航 YAML 的到点容差与位置锁存设置。
作业站需要使用下一节的独立整套入口（`start_navigation:=true`）。Nav2 先前往沿目标朝向后退 0.60 m 的预停点，确认停稳并撤销粗导航租约后，再用独立控制器分段转向或前移。每次短动作后停稳重测，局部代价地图检查矩形轮廓扫过的区域。精对准结束后，任务适配器还会核对新的停稳样本，以及位置误差不超过 5 cm、朝向误差不超过 1°。当前精对准只支持正向接近，预停点也需要有可通行地面。真机精度须用现场外部测量验证。

## 独立整套入口

此命令用于后续现场测试，不属于本次本机验证。停止原来的导航和运动桥接；公共后端、适配器、独立输出进程建议放在同一个自己的容器。可先使用网页“站起”，确认站立反馈后再准备导航；“准备”本身仍不自动站起。

```bash
export DOG_TASK_API_ROOT=/实际路径/dog-task-api-main
# DOG_CTRL_TOKEN 由自己的部署环境注入。
ros2 launch go2_task_adapter task_api.launch.py \
  database:=/work/zyh_ws/maps/lab_v1_database \
  map_directory:=/work/zyh_ws/maps/lab_v1_navigation_guarded_20261026 \
  start_navigation:=true start_odometry:=true \
  use_sim_time:=false physical_commands:=true
```

这个入口将原离线导航的 `start_cmd_vel_bridge` 固定为 false；只有新增任务输出进程向宇树发送请求。速度路径是：

```text
Nav2 → 原离线定位速度门控 → /go2/offline/cmd_vel
     → 独立任务输出进程（短租约、限速、沿用补偿）→ /api/sport/request
```

`physical_commands` 默认 false，只发布 `/go2/task/cmd_vel_sent` 预览，不创建 `/api/sport/request` 发布者。禁止与 `use_sim_time=true` 同时启用真实输出。不要同时启动原有的运动桥接或其他导航控制方。

公共 HTTP 服务与网页服务都只监听回环地址。笔记本看容器／NX 上的网页应使用 SSH 本地端口转发，例如 `ssh -N -L 18291:127.0.0.1:18291 unitree@NX地址`，再打开笔记本的 `http://127.0.0.1:18291`。该网页方式无需把控制 API 暴露到局域网。

如部署的低频本体状态话题名称不同，可用 `battery_topic:=实际话题名` 指定。回放模式不显示真机电量。低电量只提醒，阈值沿用公共服务端配置（默认低于 15%）。
Nav2 Humble 的动作结果不返回细因。页面会优先显示与目标关联的故障诊断，缺少对应记录时显示本次未收到故障详情。

## 网页实时障碍与局部代价地图

`task_api.launch.py` 在启动网页时默认启用 `start_display:=true`。编译并重启本任务入口后，
网页勾选“实时障碍”“局部代价图”“实时点云”即可；导航节点和回放命令不变。
只需转发网页端口 18291，浏览器经网页代理访问展示进程，无需额外转发 18092 或配置跨机 DDS。

| 网页图层 | 实际数据 | 含义 |
|---|---|---|
| 实时障碍 | `/local_costmap/costmap_raw` | 只显示 MPPI 当前局部图的致命格（254）；不把内切格或膨胀格冒充实测障碍 |
| 局部代价图 | `/local_costmap/costmap_raw` | 显示空地、膨胀软代价、内切格、致命格及未知格 |
| 实时点云 | `/cloud_registered_body` | 按扫描时戳变换到 map；仅展示抽稀，最多 8000 点、每秒最多处理 2 帧 |
| 全局规划路径 | `/tracking_path`（整套入口）或 `/plan`（附加模式） | 蓝色实线与任务站点连线分开。整套入口显示送给控制器的路线，恢复后显示验证过的剩余路径；RViz 可用 `/plan` 查看原始规划 |
| 全局图（含膨胀） | 当前不提供 | 本组 3D A* 的地形/障碍存储不是 Nav2 二维全局图；其占位图不代表全局规划内部数据 |

实时障碍不是完整的全局障碍历史，也不是全部雷达回波；它表示当前局部代价地图判定的致命格。
网页下方明确报告全局图不提供的原因。静态底图继续来自启动指定的地形地图。

“全局规划路径”默认勾选，可单独隐藏。编译并重启本包任务入口、刷新网页即可加载扩展，
启动参数和 SSH 端口转发不变。路径为只读显示，不参与规划与控制；本包不修改公共前后端源码。
非 map 路径按发布时戳变换，变换失败时显示原因，不用最新 TF 凑合对齐。
同一导航目标执行时保留最新有效路径，不按实时点云的两秒规则过期。
新目标、取消、完成、定位失效、里程计断流或导航动作服务退出时清除旧路径；恢复后等待新路径。
路径本身不带目标 UUID，展示端依据动作状态和发布时间关联目标；这不是对执行结果的判断。
尚无导航动作状态的单独算路调试，路径最多显示 30 秒。

只读进程 `task_display` 默认监听 `127.0.0.1:18092`，可用 `display_port:=其他端口` 修改，
或 `start_display:=false` 关闭。该进程不发布 TF、目标、速度或宇树请求；退出不会取消导航任务。
它使用 `/offline_map/identity` 核对地图身份，使用 `/offline_localization/localization_available`
确认定位可用（不依赖运动放行状态，避免因障碍触发停车就把诊断图隐藏）。
点云和局部图按输入原时间戳查 map 变换，查不到则重试最新待处理帧，绝不回退最新 TF。
网页局部栅格只能表达平面旋转，找平残差不超过 5° 时采用 yaw 俯视近似（6 m 边长在 5° 时的投影长度误差约 2.3 cm）；
大于 5° 拒绝显示并报告原因，不把本图当作坡面三维地图。该近似仅影响显示，导航仍使用原始代价图。
定位失效、身份不符、源时间戳过期、重复时间戳或墙钟超过 2 秒没有新数据时隐藏旧图；
暂停或播完 bag 也会隐藏，不会把冻结画面当实时数据。

本机排查只读接口：

```bash
curl --noproxy '*' http://127.0.0.1:18291/display/status
```

`obstacles.fresh`、`local_costmap.fresh`、`points.fresh` 表示各层当前是否有有效数据；
`nav_status` 给出缺数据、定位或 TF 的原因。此 HTTP 接口不发送控制请求。

网页代理 `task_web` 与独立输出进程一起运行在 NX；笔记本只打开转发后的浏览器页面。私有授权消息使用同一台机器的单调时钟，不支持把遥控代理另起在笔记本上直连 NX 的私有遥控话题。

## 网页遥控与姿态怎么用

1. 用本包 `task_api.launch.py` 启动，默认 `manual_control=true`、`posture_control=true`。原公共项目的假狗网页不会自动变成本入口。
2. 在“准备”页点击“站起”或“趴下”；任务执行中或人工持权时，自主姿态按钮按公共规则禁用。动作结束后重新准备导航。
3. 在“接管”页点“申请接管”。等待显示“已接管”；**方向键只有此时才出现**，未接管不显示是正常的。
4. 按住方向按钮移动，松手停车。网页保活、状态推送和独立输出短租约共同约束输出；关闭网页或进程后旧按键不能恢复。
5. 需要回到导航时先松手，再点“交回”。任务保留暂停状态，需要点击“继续”才重新执行。
6. 动实体遥控器会切到实体遥控器持权。用完松开摇杆／按键，保持至少 1 秒安静后点“交回”。缺少回零消息时不会假定遥控器已经松开。

接管和站起趴下不依赖定位或 Nav2 已就绪，但需要新鲜的本体运动状态，站起趴下还需要实际模式反馈。只测这些接口时可设 `start_navigation=false`；仍需指定配套地图目录用于网页底图。不要同时运行原来的运动桥接。

Go2W 姿态模式参考 CESTC 提供的配置：0/1/3 表示站立，5 表示趴下，6/8 表示切换中；7 阻尼显示未知，不冒充已趴下。动作编号核对了[宇树 SDK 定义](https://github.com/unitreerobotics/unitree_sdk2/blob/main/include/unitree/robot/go2/sport/sport_api.hpp)。本机验证使用模拟反馈；仍需在这台机器狗上核对模式和动作效果，B2 不能直接套用这组模式。

控制权保存在本次 `data_dir/authority.json`。重启不等于交回；重启后原按键票据作废，人工持权状态仍保留，需显式交回或重新确认接管。不要通过删除状态文件强行恢复自主输出。

本入口可用 `manual_control:=false posture_control:=false` 关闭新增能力。原在线／离线启动文件不引用这个包，不受这些开关影响。

## 实现与验证范围

- `adapter.py`：公共契约实现，不重写公共业务状态机。
- `ros_backend.py`：实际 TF、地图身份、定位与里程计观测，异步 Nav2 目标和取消；迟到目标应答仍撤销。
- `maps.py`：地图内容身份、PNG 导出、未知区域和静态目标预检。
- `guard_node.py`、`lease.py`、`authority.py`：独立输出、控制权锁存、逐步姿态动作、过期／重放和遥控器优先处理。
- `web.py`：原版网页与 SDK 类的接线；只向本组私有接口发布遥控请求。
- `display.py`、`display_node.py`：原始局部代价图、点云到网页的只读展示；独立进程，源戳TF和过期检查。
- `launch/task_api.launch.py`：独立任务入口；任一关键进程退出会关闭本入口。

```bash
export DOG_TASK_API_ROOT="$HOME/下载/dog-task-api-main"
colcon test --packages-select go2_task_adapter --event-handlers console_direct+
colcon test-result --test-result-base build/go2_task_adapter --verbose
```

测试需要本机 Unix socket、回环 HTTP 和隔离 DDS；不连接 NX、不发布实际运动请求。测试报告不代表真机成功率。网页实时图、物理停稳门限、低速对准效果、遥控器和其他运动来源交接仍需后续现场验证。

公共仓只读一致性档在未启动导航的本机入口上，操作人校验和已接管状态等缺夹具项目保留跳过，不当作完整接口验收通过。接管、交回、姿态的公共 HTTP 流程另用确定性导航替身联调；实际 DDS 输出在隔离域使用模式反馈替身验证。

退出 launch 用 Ctrl+C。正常退出清理自己的 socket；异常断电可能留下 socket。本程序不自动删除已有 socket，确认旧实例已退出后，仅清理本次运行目录的 `adapter.sock`，不要删除地图或其他实例目录。

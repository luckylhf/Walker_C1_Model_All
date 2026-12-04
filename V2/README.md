# Walker C1 V2 模型整合包

无手、Lite 手、假手和 DH116S 四种整机共用同一套 V2 本体、腕部、脚底胶囊和关节参数。另有 [V2 无手布颈套样件](neck_sleeve_preview/README.md)，下列截图为 V1 参考。ROS 2 包名为 `walker_c1_description`。

## V1 参考截图

![URDF-C1](docs/1、URDF-C1.png)

![MuJoCo-C1](docs/2、Mujoco-C1.png)

![USD-C1](docs/3、USD-C1.png)

## 模型入口

| 文件 | links / joints | 转动关节 | 总质量 |
| --- | --- | --- | --- |
| `urdf/walker_c1.urdf` | 40 / 39 | 31 | 54.74602316 kg（V2） |
| `urdf/walker_c1_with_dh116s.urdf` | 76 / 75 | 53（含 10 个从动关节） | 55.39672856 kg（V2） |
| `urdf/walker_c1_with_Uhands.urdf` | 66 / 65 | 53 | 55.1798499704604 kg |
| `urdf/walker_c1_with_dummyhands.urdf` | 42 / 41 | 31 | 54.88002316 kg |
| `urdf/ubt_left_hand_v3_lite.urdf` | 13 / 12 | 11 | 0.2169134052302033 kg |
| `urdf/ubt_right_hand_v3_lite.urdf` | 13 / 12 | 11 | 0.2169134052302033 kg |
| `mujoco/walker_c1.xml` | 对应无手整机；含自由基座、地面 | 31 个力矩执行器 | 同无手版 |
| `mujoco/walker_c1_with_dh116s.xml` | V2 本体与 DH116S 双手 | 31 个本体力矩驱动、12 个手部位置驱动 | 同 DH116S URDF |
| `mujoco/walker_c1_with_Uhands.xml` | 对应带手整机；含自由基座、地面 | 53 个力矩执行器 | 同带手版 |
| `mujoco/walker_c1_with_dummyhands.xml` | 对应假手整机；含自由基座、地面 | 31 个力矩执行器 | 同假手版 |
| `usd/original/walker_astron_v1_sensorKpkd.usd` | 原始无手版本；含 5 个相机和 2 个 Isaac IMU | 身体 31 | 原始资产参数 |
| `usd/generated/walker_c1_with_Uhands.usd` | 由带手 URDF 重建；含 5 个相机和 2 个 Isaac IMU | 53 | 同带手版 |

整机以 `base_link` 为根；独立左右手分别以 `L_hand_base_link`、`R_hand_base_link` 为根，不包含整机腕部安装变换。URDF 长度单位为 m，关节角度为 rad。

## 包内资源

| 路径 | 内容 |
| --- | --- |
| `urdf/` | 四份整机及两份独立 Lite 手部 URDF |
| `meshes/body_v2/` | 公司无手 V2 的 32 个本体 STL，含新版左右腕部 |
| `meshes/foot_hulls/` | 左右脚离线凸包 STL，由 V2 脚部外形生成 |
| `meshes/U_Hand/left_hand/`、`meshes/U_Hand/right_hand/` | 旧 Lite 左右手各 13 个原始 STL |
| `meshes/DH116S_Hand/left_hand/`、`meshes/DH116S_Hand/right_hand/` | 新手左右各 17 个厂家 STL |
| `meshes/DH116S_Hand/adapter.stl` | DH116S 左右侧共用的法兰 STL |
| `meshes/Dummy_Hand/` | 左右假手的外观及碰撞 STL |
| `mujoco/` | 四份整机 XML 与用于网格碰撞的凸包 |
| `usd/original/` | 原始主 USD、5 个子 USD 及附属文件 |
| `usd/generated/` | 由 URDF 重建的单文件带手整机 USD |
| `launch/`、`config/display.rviz` | ROS 2 显示入口和 RViz 配置 |
| `config/hand_mounts.json` | 灵巧手安装参数 |
| `config/collision_exclusions.json` | MuJoCo 额外装配碰撞排除对及原因 |
| `config/dh116s.json` | DH116S 厂家驱动与联动参数的构建输入，含厂家命令范围 |
| `config/*_joints.json` | MJCF 关节顺序、home 姿态及源速度限位。DH116S 另记录执行器顺序和收紧后的仿真命令范围 |
| `关键参数/` | 无手、Lite、假手和 DH116S 四种整机的 link、joint CSV 参数表 |
| `script/build_models.py` | 从源文件重建四种整机的 URDF 和 MJCF |
| `script/dh116s.py` | 整机生成器的 DH116S 装配、联动与命令范围处理模块 |
| `script/check_dh116s_sweeps.py` | 在 MuJoCo 中复测 DH116S 双手开合轨迹 |
| `script/package_manifest.py` | 导出 Git 工作区的 V2 交付副本，生成和校验 SHA-256 清单 |
| `script/view_mujoco.py` | MuJoCo 查看入口 |
| `script/urdf2usd.py`、`script/model_inertials.py` | URDF→USD 转换与惯性校验 |
| `script/foot_collisions.py`、`script/augment_sensors.py` | C1 脚底布局与传感器搬运 |
| `docs/` | URDF、MuJoCo、USD 展示图和脚底碰撞示意图 |
| `docs/source/` | `body_v2.urdf.xml` 为公司无手 V2 原始 URDF；以及 Lite 手、假手和 DH116S 的源文件 |
| `tests/` | URDF 重建、MJCF 对照和交付清单测试，随 ROS 安装包分发 |

ROS 2 使用 `urdf/` 中的模型。网格统一引用 `package://walker_c1_description/meshes/...`，安装本 ROS 包或将该包名映射到本目录即可解析，双手网格也在包内。Isaac Lab 可从整机 URDF 导入，脚底胶囊的导入选项见下文。`usd/generated/walker_c1_with_Uhands.usd` 对应 V2 本体的 Lite 手整机。

## 从源文件重建 URDF

在可写的 V2 包目录（本 README 所在目录）运行以下命令。第一条用 Python 3.9 或更高版本的标准库重建四份整机和两份独立 Lite 手部 URDF。第二条在临时目录中只放入脚本与源文件，用 `-E -B -S` 隔离 Python 环境、关闭字节码写入并跳过 site-packages，验证 `--urdf-only` 只依赖标准库。测试还逐字节比较六份 URDF，并检查四份整机的 MuJoCo 编译属性。

```bash
python3 script/build_models.py --urdf-only
python3 tests/test_build_urdfs.py
```

四种整机均从 `body_v2.urdf.xml` 重建本体。各带手版在同一套本体上加入对应的手部、安装变换与碰撞配置。模型统一设置 `fusestatic="false"`、`boundmass="0"` 并去掉源 `meshdir`。

省略 `--urdf-only` 时，还会重建四份整机 MJCF、碰撞凸包和左右脚离线凸包，并从对应的整机 URDF 同步四种整机的连杆表、关节表和关节 JSON。全量构建需要 NumPy、SciPy、trimesh 和 MuJoCo。每份 MJCF 都会在发布前用对应的 URDF 校验模型名、碰撞网格引用、质量与惯量、`home` 各连杆位姿、自碰撞排除对和执行器，并检查两组 IMU 定义。可单独运行 `python3 tests/test_mjcf.py` 核对四份交付 MJCF。

## 配色与腕部装配

主体为白色 `1 1 1 1`。`waist_yaw_link`、`waist_pitch_link`、左右 `shoulder_pitch_link`、`wrist_pitch_link`、`hip_pitch_link`、`ankle_roll_link`、Lite 手和假手为深灰色 `0.2 0.2 0.2 1`。DH116S 保留厂家白色手掌和指节、深灰色指尖，左右腕部法兰使用本体白色。各模型的 URDF 和对应 MJCF 配色一致。

四种整机的左右腕部外观和碰撞均使用公司新版 STL，MuJoCo 碰撞凸包由相应的新 STL 生成。下表是 Lite 手相对 `wrist_roll_link` 的现有固定变换。

左右 `wrist_pitch_link` 的交付网格各移除了两个约 42 mm 长的外露定位针实体，保留腕部其余三角面和原 URDF 的惯性参数。MuJoCo 碰撞凸包和生成的 Lite USD 同步使用清理后的网格。

| 安装关节 | xyz (m) | rpy (rad) |
| --- | --- | --- |
| `L_hand_mount_joint` | `0 0 -0.0499` | `pi 0 -pi/2` |
| `R_hand_mount_joint` | `0 0 -0.0499` | `pi 0 pi/2` |

假手的固定安装 Z 为 −0.0485 m，定义见 `docs/source/dummy_hands.urdf.xml`。Lite 和假手沿用现有安装位姿，本体关节与惯性取自 V2。

按现有安装位姿测量，两版左右腕与手基座的 MuJoCo 凸包重叠由约 6 mm 变为约 7 mm。腕部与手基座同属固定装配，现有碰撞过滤排除了该装配内部接触。实体孔位和装配干涉仍需实测。

## DH116S 装配

新版左右腕部通过固定法兰连接手基座，沿用雷塞整机 URDF 的变换。手基座相对腕部沿局部 Z 轴偏置 −50 mm。整机 URDF 保留厂家线性 `mimic`，并将双侧拇指驱动 `finger12` 的限位收紧为 `[0.022, 1.227] rad`，使 `finger13` 在驱动全行程内落在 `[0, 1.13] rad`。手指力矩和速度字段沿用源文件的零值。法兰质量和惯量沿用雷塞整机 URDF，每件为 11.522 g。

MuJoCo 使用厂家的二次关节联动和位置控制参数。每手有 6 个位置驱动和 5 个联动关节。生成器在二次模型和 URDF 线性模型的从动止挡处都预留 5 mrad，据此计算仿真指令范围。例如，左右拇指驱动 `finger12` 从 `config/dh116s.json` 的厂家范围 `[0, 1.4] rad` 收紧到 `[0.022, 1.227] rad`。各驱动的最终范围见 `config/walker_c1_with_dh116s_joints.json` 的 `hand_command_ranges_rad`。手指接触采用厂家启用接触的指节，法兰使用网格碰撞。

在 V2 包目录运行 `python3 script/check_dh116s_sweeps.py` 复测两条轨迹。两条都从 `home` 开始，关闭重力，使用场景的 2 ms 步长。MuJoCo 3.3.7 的结果如下。

- 双手同步从命令下限上行 1 s，保持 1 s，再下行 1 s 并保持 1 s。10 个从动关节均在限位内。最深的指间接触距离为 −9.295 mm，发生在右手拇指 `finger13_link` 和食指 `finger23_link` 之间。
- 两侧拇指根部 `finger11` 的位置指令保持在 `home`，其余手指指令上行 3 s，保持 0.5 s，再下行 3 s。最小限位余量为 −2.520 mrad，左手食指从动关节 `L_hand_finger22` 峰值为 1.752520 rad，上限为 1.75 rad。双侧拇指从动关节 `finger13` 均在限位内。

接触深度和限位余量随轨迹及 MuJoCo 版本变化。实体装配和有负载的抓取仍需验证。

## ROS 2 构建与显示

在已安装 ROS 2 的环境中，将本目录放入工作空间的 `src/` 下，或显式指定包路径：

```bash
colcon build --base-paths /path/to/Walker_C1_Model_All/V2 --packages-select walker_c1_description
source install/setup.bash
ros2 launch walker_c1_description display.launch.py variant:=no_hands
ros2 launch walker_c1_description display.launch.py variant:=with_Uhands
ros2 launch walker_c1_description display.launch.py variant:=with_dummyhands
ros2 launch walker_c1_description display.launch.py variant:=with_dh116s
```

运行依赖见 `package.xml`。启动文件直接读取 URDF 和对应的关节 JSON。各整机用于查看的双膝初始值均为 `0 rad`。Lite 手的 `with_hands` 启动参数仍可作为 `with_Uhands` 的兼容别名。`rviz:=false` 关闭 RViz，`gui:=false` 用命令行版关节状态发布器代替滑块窗口。无图形环境同时传入 `rviz:=false gui:=false`。

## MuJoCo 查看

MuJoCo 仿真和 sim2sim 使用上表 `mujoco/` 下对应变体的 MJCF。四份 XML 均定义了浮动基座、力矩执行器和地面，并通过相对路径引用包内网格，移动时需保留目录结构。

若自行用 MuJoCo 的 URDF 导入器读取整机 URDF，需要先将 `package://` 网格引用解析到包内实际文件，例如 V2 无手版的 `meshes/body_v2/base_link.STL`。若在导入副本中使用绝对路径，请设置 `strippath="false"` 以保留子目录。DH116S 的左右 STL 已使用 `L_dh116s_`、`R_dh116s_` 文件名前缀，导入时能区分两只手和本体网格。

MuJoCo 3.3.7 和 3.10.0 直接导入 URDF 时，DH116S 的 `mimic` 不会生成联动约束。需要驱动双手时，加载 [`mujoco/walker_c1_with_dh116s.xml`](mujoco/walker_c1_with_dh116s.xml) 或使用下方的 `--dh116s` 命令。该 MJCF 同时提供 10 条联动约束、双手位置驱动、浮动基座及自碰撞排除对。

四种整机模型已在 MuJoCo 3.3.7 和 3.10.0 上通过编译检查。在安装了 MuJoCo Python 包的环境中，于本包目录执行以下命令。

macOS：

```bash
mjpython script/view_mujoco.py
mjpython script/view_mujoco.py --hands
mjpython script/view_mujoco.py --dummyhands
mjpython script/view_mujoco.py --dh116s
```

Linux 等环境：

```bash
python script/view_mujoco.py
python script/view_mujoco.py --hands
python script/view_mujoco.py --dummyhands
python script/view_mujoco.py --dh116s
```

查看器默认暂停，并初始化到 `home` keyframe。加 `--simulate` 可运行无控制器的被动重力仿真；包内没有站立控制器，不能据此期待机器人保持站立。默认隐藏 group 3 的碰撞体，可在查看器中启用该组以检查凸包和脚底胶囊。

在自己的程序中加载 XML 时，显式恢复合法初始姿态：

```python
import mujoco
m = mujoco.MjModel.from_xml_path('mujoco/walker_c1.xml')
d = mujoco.MjData(m)
mujoco.mj_resetDataKeyframe(m, d, 0)
mujoco.mj_forward(m, d)
```

若 macOS 的 `mjpython` 报 `otool` / Xcode 许可相关错误，并且已安装 Command Line Tools，可仅在本次启动时指定工具环境：

```bash
DEVELOPER_DIR=/Library/Developer/CommandLineTools mjpython script/view_mujoco.py --hands
```

### 场景与碰撞

四份 XML 均直接包含渐变天空、蓝灰棋盘地面和两盏定向灯，无需额外场景脚本。平面 `size=0 0 0.1` 为无限显示，地面位于 `z=0`，摩擦参数为 `0.8 0.005 0.0001`；时间步长 `0.002 s`，积分器为 `implicitfast`。

除脚底外，使用网格碰撞的部件各对应一个凸包。无手版有 30 个碰撞网格，Lite 版有 56 个，假手版有 32 个，DH116S 版有 52 个。各版另有 14 个脚底胶囊和一个地面。相邻装配组件及已知内部重叠对被排除自碰撞，额外排除对见 `config/collision_exclusions.json`。各版腕部凸包从新版 STL 生成。

DH116S 有 6 个导出的碰撞 STL 含退化三角面，左手为 `finger23`、`finger42`、`finger52`、`finger53`，右手为 `finger23`、`finger52`。MuJoCo 能按凸包编译和接触求解。下游工具若要求严格水密，应单独校验这些 STL。

当前四份 MJCF 的踝部接触使用同一套 V2 脚底胶囊。左右整脚凸包单独保存在 [`meshes/foot_hulls/`](meshes/foot_hulls/) 中，用于离线检查。重建器也会更新 `mujoco/meshes_collision/Dummy_Hand/` 下的双手碰撞网格。假手的视觉几何使用 `meshes/Dummy_Hand/` 下的原始 STL。

质量、质心及完整惯量来自 URDF。本体和 Lite 手的转动关节使用直接力矩 motor，范围取源 effort。DH116S 使用位置驱动和厂家二次联动。源 velocity 限位记在参数表和关节 JSON 中，MJCF 驱动的速度由动力学求解。

按索引读写 MJCF 时，关节顺序以关节 JSON 的 `joint_order` 为准，其中不含自由基座。Lite 和 DH116S 的 URDF 文本顺序与该顺序不同，跨格式对接时按关节名映射。V2 本体保留了源 URDF 的左右质量差，共 7 对镜像连杆，绝对差约 0.041–2.9 g。Lite 左手 `L_little_mpp_joint` 的 URDF 轴长沿用源值约 0.9999956，生成 MJCF 时会归一化。

本体和 Lite 关节采用原有无附加阻尼和 armature 的设置。DH116S 手指采用厂家阻尼和 armature。`home` 是查看用的合法初始姿态。V2 四种整机的双膝、双踝均为零。恢复关键帧并执行 `mj_forward` 后，左右脚底胶囊最低点均距地面 2.00 mm，接触数为零。在 0.2 s 被动步进中，四种整机的双脚均约在 0.02 s 首次触地。首次检出接触的步从 0.020 s 开始，`mj_step` 返回时 `data.time` 为 0.022 s。两个 IMU link 提供理想 gyro、accelerometer、framequat；MuJoCo 模型未复制 USD 相机及 Isaac 专属传感器设置。

使用原生 MuJoCo 检查 MJCF 场景。部分第三方网页查看器可能将无限地面显示为巨大纯色面并拾取为 `worldbody`，影响鼠标视角操作；本包保留原生 MuJoCo 的场景定义，不为该显示问题修改模型。

## 脚底碰撞体

四种整机共用的 V2 左右脚最低平面在踝 Roll 坐标 `Z = −52 mm`。每脚使用 7 根半径 11.5 mm 的胶囊，轴心位于 `Z = −40.5 mm`。投影沿 X 覆盖 `−72～152 mm`，面积约占最低平面外轮廓的 90.46%（轮廓内孔也计入面积），投影距外沿的最小余量约 0.55 mm。

| V2 胶囊位置 | Y (mm) | 直段 X 范围 (mm) |
| --- | ---: | ---: |
| 前掌两侧 | ±33 | 62～99 |
| 鞋跟两侧 | ±31.5 | −47.5～−38 |
| 两条长胶囊 | ±16 | −58.5～134.5 |
| 中线 | 0 | −60.5～140.5 |

中线胶囊含两端圆头长 224 mm，比 V1 的 259 mm 短 35 mm。

![V2 左脚搭配七根脚底胶囊的安装与剖面示意](docs/4、C1左脚_胶囊碰撞_示意图.png)

### 物理仿真与 Retarget 离线检查

四种整机共用同一套脚底碰撞参数。URDF 将每脚的 7 根直段写成 `<cylinder>`，直接导入 MuJoCo 时会得到每脚 7 个圆柱。正式 MJCF 和本包生成的 Lite USD 使用带半球端帽的胶囊。脚部原始外形 STL 仅用于显示和生成离线凸包。

- **Isaac Sim / Isaac Lab**。URDF 1.0 用 `<cylinder>` 保存胶囊半径和直段长度，按原样读取时是两端平齐的圆柱。用 Isaac Lab 2.1 从 URDF 导入训练资产时，在 `UrdfFileCfg` 中启用 `replace_cylinders_with_capsules=True`。导入生成 USD 后，核对每只踝部有 7 个启用碰撞的 `Capsule`。本包现有的 `usd/generated/walker_c1_with_Uhands.usd` 包含 V2 的原生胶囊。`usd/original/` 中的参考资产保留其自身的碰撞配置。[Isaac Lab 2.1 导入源码](https://github.com/isaac-sim/IsaacLab/blob/v2.1.0/source/isaaclab/isaaclab/sim/converters/urdf_converter.py#L119-L120)
- **MuJoCo**。四份 MJCF 的踝部接触均使用胶囊。脚部原始 STL 仅由关闭碰撞的 `visual` 几何引用。物理接触由 MJCF 中的原生 `capsule` 计算，`size` 依次是半径和直段半长。
- **Retarget**。整脚凸包用于离线检查落脚高度、脚地穿透、脚与平台碰撞，以及全身自碰模式下的脚与脚、脚与腿碰撞。包内保留 `meshes/body_v2/` 的左右脚外形 STL 和 `meshes/foot_hulls/` 的独立凸包 STL。两组文件都是离线几何资源。MuJoCo 接触仍由正式 MJCF 中的胶囊计算。

## USD

原始 USD 是 V1 传感器参考，生成的 Lite 手 USD 使用 V2 本体、腕部与脚底。两份 USD 均为 Z 轴向上、米制。

参考资产（含 `395eddd` 的左鱼眼相机位置修正）：

```text
usd/original/walker_astron_v1_sensorKpkd.usd
```

保留 5 个相机和 2 个 Isaac IMU；仍为无手版本，不等同于带手 URDF 的装配变体。主文件依赖 `SubUSDs/` 中的 5 个子文件，移动时应保留整个目录结构。`OmniPBR.mdl` 由目标 Omniverse/Isaac 运行时提供；文件名中的 `astron` 和内部 prim 名称保留。

自洽资产，由包内 URDF 重建：

```text
usd/generated/walker_c1_with_Uhands.usd
```

为单文件，默认 prim 是 `/walker_c1`，含 66 个刚体（质量、质心、惯量取自 URDF）、53 个转动关节、12 个固定关节、114 个网格（58 视觉 + 56 原始碰撞网格）和 14 个脚底胶囊，以及从原始资产搬运来的 5 个相机和 2 个 Isaac IMU。相机挂在 `head_pitch_link` 下，分别是 `head_stereo_left_Camera`、`head_stereo_right_Camera`、`head_fisheye_left_Camera`、`head_fisheye_right_Camera`、`head_jaw_Camera`；IMU 为 `body_imu/body_imu` 和 `head_imu/head_imu`。传感器位姿各写成一个 `xformOp:transform`，相对所属 link 的位姿与原始资产一致，最大分量差小于 `1e-7`。

生成 USD 通过关节局部坐标系保留 URDF 的有符号轴，左右手的 `thumb_cmp`、`thumb_mpp`、`thumb_ip` 六个关节也保持原角度正方向。直接写入 USD 的关节角度属性时，将 URDF 或 MuJoCo 的弧度换算成度。

重建于包目录执行，依赖 `usd-core` 和 `numpy`，先生成整机 USD，再搬运传感器：

```bash
python3 script/urdf2usd.py urdf/walker_c1_with_Uhands.urdf usd/generated/walker_c1_with_Uhands.usd
python3 script/augment_sensors.py usd/original/walker_astron_v1_sensorKpkd.usd walker_astron_v1 \
  usd/generated/walker_c1_with_Uhands.usd walker_c1
```

`urdf2usd.py` 要求每个连杆恰有一组完整惯性且质量为正，所有引用的网格均可读取。脚本会重新打开暂存的 USD，校验刚体覆盖、逐连杆质量、质心、惯性张量和总质量，再替换目标文件。遇到缺失资源或校验失败时，旧文件保持原样。转换成功后，第二条命令负责搬运相机和 IMU。

已知差异：生成 USD 不含材质绑定，网格以默认材质显示；原始相机的镜头畸变 API（`OmniLensDistortionOpenCvPinholeAPI`、`OmniLensDistortionOpenCvFisheyeAPI`）未随属性一起应用，`omni:lensdistortion:*` 参数仅作为普通属性保留；原始资产中的中间 Xform 层级已展平。

随包生成的整机 USD 为 Lite 版。当前转换器会拒绝带 `mimic` 的 URDF。DH116S 仿真使用正式 MJCF，手指联动和驱动参数在该模型中定义。

## 验证范围

历史源文件审计使用的三份 `docs/source/*.package.xml`、源哈希清单 `docs/source_manifest.json` 和核验记录 `docs/VALIDATION.md` 保存在本地 V2 工作区，由 `.gitignore` 排除。V2 交付包包含重建所需的五份源 URDF XML 和上述复现测试。

V2 无手版已核对源 URDF 的关节和惯性、32 个网格哈希、参数表、脚底投影，以及 MuJoCo 编译、运动学和 0.2 s 被动步进。

已用 `colcon` 完成 ROS 2 包的构建与安装，安装目录中的布颈套已在 MuJoCo 加载。RViz 和目标 Isaac Sim 运行、站立、抓取和真机仍待验收。

## 生成交付清单

在 Git 仓库根目录，从当前工作区导出 V2。导出会包含 Git 跟踪文件和未被忽略的新文件，并自动生成交付清单。

```bash
release_dir="$(mktemp -d)/V2"
python3 V2/script/package_manifest.py --stage "$release_dir"
python3 "$release_dir/script/package_manifest.py" --check --root "$release_dir"
```

将导出目录连同生成的 `docs/package_manifest.json` 一起打包。接收方解包后可用 `--check` 校验。若从某次已提交的版本归档，先用 `git archive <提交>:V2` 导出，再在解包目录运行 `package_manifest.py --write`。清单记录交付文件，跳过 Git 元数据、常见运行缓存和清单本身。

## 许可与来源

身体源文件来自 `walker_astron_description`，手部源文件来自 Lite 和 DH116S 厂家包。资源来源及许可范围见 [NOTICE.md](NOTICE.md)，Apache 2.0 全文见 [LICENSE](LICENSE)。

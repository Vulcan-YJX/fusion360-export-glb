# Fusion 360 → GLB + 机床运动模型

从 Fusion 的当前装配导出几何和关节，供自研 CNC 仿真器读取。每次导出在所选位置新建一个目录，包含两个必须一起交付的文件：

| 文件 | 内容 |
| --- | --- |
| `machine.glb` | glTF 2.0 二进制网格。每个装配实例对应一个可独立定位的节点；几何在该部件的局部坐标系中。直接打开 GLB 看到的是导出时的静态姿态。 |
| `machine.json` | 装配实例、关节、限位、传动比例、刚性组、运动树和非树约束。匹配 K300 V5 抽屉版时还会写出机床轴和刀尖/毛坯坐标系。 |

脚本在 Fusion 内运行，不依赖额外 Python 包。不修改、另存或上传 Fusion 文档。保留 `.f3d` / `.f3z` 作为可编辑源文件；仿真器读取上面两个导出文件即可。

## 安装和导出

1. 下载或克隆本仓库。保留 `FusionExportGLB/` 整个目录，不要只复制 `.py`。
2. 在 Fusion 打开目标装配。K300 建议用 **Ultron CNC K300 - Motor Linked 5-Axis** 的 **V5 抽屉版**，或导入同版 `K300_MS42_drawer.f3d`。建议把时间轴置于末尾并停在已知姿态（K300 推荐停车位）。若要交付稳定版本，先保存或确认当前未保存的修改确实应纳入导出。
3. 进入 **实用程序（Utilities）→ 附加模块 → 脚本和附加模块（Scripts and Add-Ins）→ 脚本（Scripts）**。用添加现有脚本按钮选中 `FusionExportGLB/` 文件夹，再选中 **FusionExportGLB** 点 **运行（Run）**。
4. 选择一个输出位置。提示是否导出隐藏几何时，**是**会纳入隐藏护罩等部件（普通 GLB 查看器也会显示这些部件）；**否**只导出可见 B-rep 几何。两种方式都保留装配层级和关节。
5. 复制生成的整个目录。先查看 `machine.json` 的 `warnings`、`profile` 和 `kinematicTree.closureConstraints`。如果 Fusion 报导出失败，先按错误中点名的关节或部件排查；不会提交只写了一半的仿真包。

在 Fusion 内的 Python 环境也可以调用 `export_design(design, output, include_hidden=True)`。`output` 的父目录必须存在，`output` 本身必须尚不存在。

## 仿真器怎样解析（schema v1）

### 坐标系和网格

- JSON 使用 **Fusion 机床坐标**，长度为 **米**、角度为 **弧度**。矩阵是长度为 16 的 **列优先**数组，使用列向量，`aFromB` 表示把 B 坐标映射到 A。不要再把米除以 1,000。
- `parts[]` 是装配实例而不是组件定义。`id` 只在当前包内有效；`occurrencePath` 用于查找来源，`cadParent` 只代表 CAD 容器，**不是运动父节点**。
- 用 `parts[].glbNode` 或节点的 `extras.partId` 建立对应关系。GLB 有一个共同根节点，将机床的 `(x,y,z)` 转为 glTF 的 `(x,z,-y)`。每个部件的节点本地矩阵在导出时等于其 `worldFromPartAtReference`；更新动画时，在这个共同根节点下写入重新求得的机床世界矩阵即可。**不要再给每个部件做一次 Y-up 转换。**

### 运动树、零点和联动

| 字段 | 读法 |
| --- | --- |
| `joints[]` | `parts` 依次是 Fusion 的 occurrence one/two。活动类为 `revolute`、`prismatic`；刚性类为 `fixed`。`referenceValue` 是**导出瞬间**的 Fusion 关节值；`limits.minimum/maximum/rest` 只有相应值启用时才非 `null`。 |
| `kinematicTree.edges[]` | 已按父先子后的顺序排列。用 `parentFromChildAtReference` 作为初值；对活动关节，用 `axisInParent` 和 `pivotInParentM`，按 `q - referenceValue` 生成平移或绕点旋转并**左乘**初值，再乘父部件的世界矩阵。轴方向已按树的父子方向调整。 |
| `motionLinks[]` | 两端是原始 Fusion 关节坐标，独立于树中轴向是否反转。以第一端为驱动时，`q2 = q2_ref + twoPerOne × (q1 - q1_ref)`；需要反驱时可反解。`twoPerOne` 已包含反向标记和单位换算。不要同时给两个耦合端相互冲突的指令。 |
| `kinematicTree.closureConstraints[]` | 未纳入生成树的关节。通过 `joint` 找到原关节、两端实例、轴/旋转中心和参考姿态。`oneFromTwoAtReference` 是导出姿态下的两端相对变换；闭环轴和旋转中心可经两端的参考世界矩阵逆变换转进各自局部坐标。非树约束可是真闭环，也可能只是冗余约束。 |
| `profile` | 自动匹配 K300 V5 抽屉版时给出轴、停车位和挂在部件上的坐标系；一般装配为 `null`。 |

`closureConstraints` 非空时，**只跑运动树不能保证闭环**。消费端要把这些约束交给求解器；若第一版不具备求解器，应拒绝运行而不是悄悄忽略。同步带、齿轮比、丝杠导程是 `motionLinks`，不要当成几何闭环。未约束且未固定的独立子装配会按导出姿态临时固定到 CAD 父级并生成警告，不会默认为自由体。

### K300 V5 抽屉版

- 刀具链：机座 → Y 横梁 → X 滑台 → Z 滑枕 → `tcp`；工件链：机座 → A 摇篮 → C 转台 → `stockBaseCenter`。**C 的旋转轴随 A 摇篮转动**。
- `feedAxes` 是 X/Y/Z/A/C；`driveJoints` 是相应的传动输入轴。双 Y 从动丝杠 `YS` 和 Z 旋转螺母 `ZN` 不占额外加工轴。可从传动输入推导进给轴，也可由进给位置反推传动动画；不要混用独立指令。抽屉是单独的维护轴，关闭为 0，前抽到 −0.480 m。
- `tcp` 是当前模型的 T1 刀尖；`stockBaseCenter` 是毛坯底面中心，**不是 G54 工件零点**。`parkJointValues` 是设计停车值，**不是回零开关坐标**。实机回零偏置、工件偏置和实际刀长必须另行设置。`homeOnlyGeometry` 标出停放姿态的柔性回线，运动时应隐藏、排除或替换成动态模型，不能当刚性碰撞件。

## 检查和限制

不需要打开 Fusion 即可运行格式测试：

```sh
python3 -m unittest discover -s tests -v
```

在仓库根目录，用导出的 K300 包与 **K300/V5_drawer/motion.json** 回放记录做验收：

```sh
python3 validate_k300.py '/path/to/export-directory' '/path/to/K300/V5_drawer/motion.json'
```

该命令核对 GLB 节点映射，并重放 23 个路点，比较刀尖相对机床和毛坯的位置/姿态（含 A、C 同时旋转）、Y/Z 传动和 7 个抽屉位置。它**不**验证连续碰撞、实际换刀或实机控制。

- 支持 Fusion `Joint` / `As-Built Joint` 的**刚性、旋转、滑动**，以及这些单自由度轴的 Motion Link；支持读取 Rigid Group。遇到未支持的活动关节（如球、圆柱、平面或销槽）、损坏关节或无法解析的传动会报错，不会无提示变成刚性。被抑制的关节不参与导出。
- 网格是 B-rep 三角化结果，颜色仅作显示近似；不输出原始 CAD 曲面、导入的网格体、柔性体、驱动动力学、碰撞组、工件切削或 G-code/RTCP 插补。不要用此包直接控制机床。
- v1 不是 URDF 或 MJCF。若后续使用物理引擎，需要转换运动树和非树约束，并另外提供质量、惯性、碰撞代理和驱动参数。

## 参考

- [Autodesk Fusion API：AsBuiltJoint](https://help.autodesk.com/cloudhelp/ENU/Fusion-360-API/files/AsBuiltJoint.htm)
- [Autodesk Fusion API：MotionLink](https://help.autodesk.com/cloudhelp/ENU/Fusion-360-API/files/MotionLink.htm)
- [Khronos glTF 2.0 规范](https://registry.khronos.org/glTF/specs/2.0/glTF-2.0.html)

# Open boundary 开／关算例

最新厚度修正版位于 `mydata/open_boundary_throw/20261216_ratio0p1`：显式设置
`thicknessratio: 0.1`，移除绝对 `shell_target_thickness` 覆盖。上游 offset 的距离
从同一份嵌入输入的唯一边平均长度计算，本次为 `0.00301296758956`。
输入仍为 11053 个三角形，embedding 与 surface sizing 均复用。

```sh
PYTHONPATH=build/bin python scripts/open_boundary_comparison/throw_elements.py \
    --resume --output mydata/open_boundary_throw/20261216_ratio0p1 \
    --thickness-ratio 0.1
```

比例模式需要先有同目录 `embedding.msh`，或通过 `--embedding-reference` 指定
已保存的嵌入输入。`thickness_settings.json` 记录平均边长、ratio 和上游距离。
薄 offset 使用当前嵌入输入自身作为不可变几何参考、`envelope_size <= 1e-7`，
避免原 embedding 的宽 envelope 超过薄 offset 的 front tolerance；源输入不改动。
`metrics.json` 分别报告单元数占比、体积占比、input-face-side 覆盖率和目标位置／
厚度残差，避免将单元数占比当作几何收敛率。

当前主算例比较构建时 **throw open-boundary elements**，采用加密后做 isotropic
remeshing 的三个相交圆环。运行：

```sh
cmake --build build --target wildmeshing -j 4
PYTHONPATH=build/bin python scripts/open_boundary_comparison/throw_elements.py
```

最新结果写入 `mydata/open_boundary_throw/20261216_dense_surface`。再次运行可加 `--resume` 跳过输入
重网格，并复用匹配的原生 Pipeline checkpoints。默认 target edge length 0.045，
5 轮 isotropic remeshing；单侧目标厚度 0.025。十二块 manifold quarter-annuli
分别调用当前代码库的 `isotropic_remeshing`，以显式 feature curves 和固定源边界
顶点保持自由边及交线；合并时核查四面相交的 seam 不含 T-junction。少量固定随机种子
的内部初始扰动用来去掉径向网格的排列规律，随后真实执行 split/collapse/swap/smoothing。
若只需在当前二进制上复算两组构建，可用 `--construction-only`，它读取已经保存的
同一份 `construction.msh`，不重新嵌入或生成 offset；其 SHA256 和执行二进制哈希
会写入 `provenance.json`。

重网格的源输入有 4000 个三角形（旧版 672 个）。本次修正 SimWild 的
`length_rel` 从 0.025 降到 0.01，并通过原生 `sizing_mesh` 指定 shell 附近的绝对
目标边长 0.035，远处背景仍使用旧目标 0.1299038106；加密集中在 shell 附近。
嵌入后的 shell 表面为 11053 个三角形，运行会分别核查 embedding 及 offset
construction 的实际表面数，少于 3000 时停止，避免又把 source 输入的数量当作
实际构建输入的数量。保留粗版 `20261216`，便于对照。

使用本次已有的粗背景 reference 复现局部 sizing：

```sh
PYTHONPATH=build/bin python scripts/open_boundary_comparison/throw_elements.py \
    --resume --embedding-length-rel 0.01 --surface-length 0.035 \
    --sizing-reference mydata/open_boundary_throw/20261216/embedding.msh
```

已有 `surface_sizing.msh` 时，`--resume` 会继续使用它；具体目标值见同目录
`surface_sizing.json`。`input_surface.vtu/msh` 和 `input_preview.png` 均显示实际
用于构建的 shell 表面，不包含背景单元。

SimWild 嵌入过程还会重新剖分
源表面，因此主对比图显示的是实际传给 prism 构建的嵌入输入；嵌入后的数量另记于
`metrics.json`。嵌入前的 isotropic 源输入另存为 `input.vtu/msh`。

两组从同一个 offset construction 分支，只切换 `throw_open_boundary_elements`：
`keep` 为 `false`，`throw` 为 `true`。两组构建迭代均为 5，保留完整背景，
`preserve_open_boundary`、post-build quality improvement、Jacobian/transition/thickness
后平滑均关闭。C++ 默认仍为 `true`，保持现有行为。
最新 dense-surface 版本的上游 offset 显式关闭 `label_growth`，只保留
`per_edge_target` marching construction；这项设置在两组中相同。march 的 fallback
顶点不保证初始目标距离，后续 prism 构建仍使用同一单侧厚度 0.025。

`comparison.png/svg` 是输入／保留／丢弃三栏图，颜色为 prism 蓝、pyramid 桃、tet 玫红。
`removed_boundary_elements.vtu` 保存被重分类的原始构造单元及其 construction row ID。
`keep_shell.vtu`、`throw_shell.vtu` 可直接打开查看无背景结果；完整网格、原生报告、
独立 Jacobian／体积／定向共形核查和结果说明也在同一目录。

下面保留的是先前 `preserve_open_boundary` 曲线约束实验，与本次 throw-elements
实验分开存放。

默认模型是三个相互垂直的平面圆环薄片，位于 XY、XZ、YZ 平面，内半径
0.75、外半径 1.0。三个环在六条径向线段上共形连接，每个环均有内外两条
自由边，输入没有实体体积。另保留了 `--geometry cube` 的方块＋竖直薄片算例。

在仓库根目录运行（`python` 必须与 CMake 中构建 Python 扩展的解释器一致）：

```sh
cmake --build build --target wildmeshing -j 4
PYTHONPATH=build/bin python scripts/open_boundary_comparison/run.py
```

默认结果目录是 `mydata/open_boundary_rings/20261216`。可指定 `--output`。
`--spacing 0.25` 可生成较粗的模型，默认 `0.125`。默认单侧目标厚度是 0.04。

```sh
PYTHONPATH=build/bin python scripts/open_boundary_comparison/run.py \
    --geometry cube --output mydata/open_boundary_cube/20261216
```

两次计算读取同一个 `construction.msh`，只改变
`quality_improvement_options.preserve_open_boundary`。两组均执行构建前的
open-boundary band 裁剪，构建迭代 5 次，启用 quality improvement，执行一个
外循环、60 次 mixed smoothing，质量目标 20、smoothing target 18，保留背景。
两组都关闭质量阶段的拓扑操作，以单独观察边界曲线拟合及坐标优化。
因此两组的单元数量相同；这不是构建前裁剪处理的消融实验。

构造网格采用规则四面体网格和径向 cube-to-sphere 坐标映射，使三个坐标平面
保持平面，圆环的内外边界成为圆的折线近似。在交点附近，先细分不属于输入
复形、但其顶点均在输入上的单纯形，再完整细分 input/background 边的星形邻域，
生成带精确父顶点对应关系的共形 offset construction。这是确定性的几何算例，
没有调用上游距离场 offset mesher。输入半径指折线顶点所在的圆，折线段本身为弦。

输出文件：

| 文件 | 内容 |
| --- | --- |
| `input.vtu` | 纯 shell 输入及自由边 |
| `construction.msh` | 两组共用的完整构造网格 |
| `off.json`、`on.json` | 传给 Python `prismatic_mesh` 的两份 options |
| `off.vtu`、`on.vtu` | 包含背景的完整混合网格 |
| `off_solid_shell.vtu`、`on_solid_shell.vtu` | 去掉背景的物理网格；圆环算例中只有 shell |
| `off.msh`、`on.msh` | 保留细小浮点量的完整输出，用于核查 |
| `comparison.png`、`comparison.svg` | 输入／关闭／开启的三栏实尺度图 |
| `rim_overlay.png`、`rim_overlay.svg` | 各环平面中的轮廓叠加图 |
| `metrics.json` | 独立距离、实际单元 Jacobian、共形性、体积及质量报告 |
| `provenance.json` | 构造说明、参数、二进制及输入哈希 |
| `off_report.json`、`on_report.json` | C++ 完整报告，包含回滚及未收敛信息 |

仅重绘和核查已有圆环结果：

```sh
PYTHONPATH=build/bin python scripts/open_boundary_comparison/render_rings.py \
    mydata/open_boundary_rings/20261216
```

距离采用开启组从不可变输入提取的参考曲线及其法向平移，对两组同一批源顶点 ID、
同一侧 skin、同一组相邻源线段重新计算距离。关闭组导出的
`open_boundary_curve_distance = 0` 表示未绑定，不能当作几何误差为零。
环交点处的参考法向会混合多个 sheet 的方向，因此报告距离是到代码定义的参考曲线，
不是到理想解析圆的距离。轮廓图只叠加能对应到原始 sheet 三角形的 skin 面，交点
transition 面省略；三维图则显示全部物理边界。

本次运行的圆环结果：

| 指标 | 关闭 | 开启 |
| --- | ---: | ---: |
| 共享配对的 skin 边缘顶点 | 561 | 561 |
| 平均曲线距离 | 0.0090993 | 0.0018134 |
| P95 曲线距离 | 0.0201322 | 0.0072486 |
| 最大曲线距离 | 0.0471421 | 0.0391096 |
| 最大 shell native AMIPS | 33.6310 | 56.1615 |
| 最大完整网格 native AMIPS | 243.6737 | 51869.6663 |

平均距离下降约 80.1%，但交点附近仍有显著残差。开启组的两个 mixed smoothing
阶段因 `input_patch_coverage_changed` 回滚，最终采用有效的拟合／背景修复检查点。
两组的 native 单元均为正，完整面共形、共享面定向相反、外边界保持不变，
体积保持；两组都未达到 AMIPS 20 的质量目标。这份结果是当前实现的真实消融，
不能表述为开启后所有交点均已修复或网格质量全面提升。

方块算例的结果和限制见该目录的 `metrics.json`：最大自由边偏移从 0.0305807
降到 0.00207583，两组均达到 AMIPS 20 目标；它不包含圆环交点的复杂情况。

# RC 临时转向极性补偿

> 迁入时的历史状态与测试夹具。命令以本仓根目录为起点。文中固件和实车描述仅适用于原记录，本仓未进行实车验证。

这项补偿只位于 `autoracer_rc_adapter` 的 ROS↔下位机边界，不修改 Core、Hooke2、0xA1 串口格式或固件。
当前固件声明为 `feature/symmetric-speed-control@d31c6046234caa785f5ed5aa391b7fe0b16fb9c9`。
旧反转补偿用于历史固件/实车组合；本轮运行记录显示开启反转时 ROS 负转角与实际正横摆相反。
因此当前状态为 **DISABLED**：命令和 PWM 派生反馈直接保留固件符号。停用后的机械方向尚待实车验证，
不能把静态测试或构建通过当成方向验证。补偿逻辑和下方可逆补丁保留，便于需要时恢复。

## 极性补偿不改变幅值

命令路径只做一次临时符号补偿，不重新缩放转角幅值：

```text
ROS 目标轮胎转角（名义范围 ±0.349 rad）
  → 临时极性补偿
  → 0xA1 steering_mrad
```

反馈路径按相反次序处理：

```text
固件 PWM 转角估计（名义范围 ±0.349 rad）
  → 临时极性补偿
  → ROS 转角估计

固件运动学横摆率估计
  → 临时极性补偿
  → ROS 横摆率估计
```

同一个开关同时作用于“发往固件的转角”“来自固件的 PWM 转角估计”和“来自固件的运动学横摆率估计”；
关闭时三条路径均不反转，开启时三条路径同时反转。
`driving_profiles.yaml` 中的 `+0.237/-0.227 rad` 仅是实车绕圈得到的诊断证据，不是运行限值或幅值标定，
绝不能写入速度生成或这条命令/反馈映射。

## 唯一开关

文件：

`src/platform/rc/autoracer_rc_adapter/src/rc_vehicle_interface_node.cpp`

编译期开关只有一处：

```cpp
constexpr bool kTemporaryFirmwareSteeringPolarityInversionEnabled = false;
```

- `true`：ENABLED，命令与 PWM 转角/运动学横摆率反馈都反向；恢复旧补偿状态。
- `false`：DISABLED，三条路径均不反向；当前产品状态，机械方向待验证。

它不是 ROS 参数，不能在运行中切换。修改后必须重新构建并重启正式运行图。

## 准备可逆补丁

以下步骤从本文档提取只包含唯一开关行的补丁：正向应用将 `true` 改为 `false`，反向应用恢复 `true`。
因为它有意不包含相邻代码，后续 `git apply` 命令固定使用 `--unidiff-zero`；永久测试还会确认源码中只有
一个开关，且正向、反向检查恰好只有一个能通过。

```bash
RC_PRODUCT_ROOT="$(pwd -P)"
RC_POLARITY_DOC="${RC_PRODUCT_ROOT}/docs/rc_temporary_steering_polarity.md"
RC_POLARITY_PATCH=/tmp/autoracer-rc-steering-polarity-disable.patch

awk '
  /^<!-- steering-polarity-disable-patch:start -->$/ {inside=1; next}
  /^<!-- steering-polarity-disable-patch:end -->$/ {inside=0}
  inside && $0 !~ /^```/ {print}
' "${RC_POLARITY_DOC}" > "${RC_POLARITY_PATCH}"

test -s "${RC_POLARITY_PATCH}"
```

先停止正式车辆运行图并确认无执行器动作，再切换源码。不要在运行图控制车辆时构建或替换二进制。

## 判定状态

```bash
if git -C "${RC_PRODUCT_ROOT}" apply --check --unidiff-zero "${RC_POLARITY_PATCH}"; then
  printf '%s\n' 'ENABLED：可以正向应用补丁来停用反转'
elif git -C "${RC_PRODUCT_ROOT}" apply --check --reverse --unidiff-zero "${RC_POLARITY_PATCH}"; then
  printf '%s\n' 'DISABLED：可以反向应用补丁来重新启用反转'
else
  printf '%s\n' 'MIXED/UNKNOWN：停止，不要强制修改' >&2
  false
fi
```

只允许出现一个确定状态。两种 `--check` 都失败表示源码上下文已改变；先审查代码和本文档，不能用
`--reject`、手工部分应用或整个文件回退。

## 停用与重新启用

固件/接线/机械方向已经修正后停用：

```bash
git -C "${RC_PRODUCT_ROOT}" apply --check --unidiff-zero "${RC_POLARITY_PATCH}"
git -C "${RC_PRODUCT_ROOT}" apply --unidiff-zero "${RC_POLARITY_PATCH}"
```

需要恢复旧临时补偿时重新启用（仅恢复开关，不覆盖其他未提交修改）：

```bash
git -C "${RC_PRODUCT_ROOT}" apply --check --reverse --unidiff-zero "${RC_POLARITY_PATCH}"
git -C "${RC_PRODUCT_ROOT}" apply --reverse --unidiff-zero "${RC_POLARITY_PATCH}"
```

重复执行会在 `--check` 阶段失败，不会再次翻转。

## 构建与验证

每次切换后：

```bash
cd "${RC_PRODUCT_ROOT}"
git diff --check -- \
  src/platform/rc/autoracer_rc_adapter/src/rc_vehicle_interface_node.cpp

./scripts/build_product.sh --rc

export PYTHONNOUSERSITE=1
export AUTORACER_SOURCE_VENDOR_SETUP=true
export AUTORACER_SOURCE_PRODUCT_SETUP=true
source scripts/ros_env.sh
colcon test \
  --packages-select autoracer_rc_adapter autoracer_rc_bringup \
  --event-handlers console_direct+
colcon test-result --test-result-base build --verbose
```

静态/单元测试只证明两条数据路径使用同一开关，不能证明机械方向。执行器验证仍需单独授权并遵守[现场运行边界](../ARCHITECTURE.md#runtime)。车辆可靠架空、周围无人且可立即断电时，以最小动作确认：

1. ROS 正转角使前轮向车左转；ROS 负转角使前轮向车右转。
2. 左转时 ROS 转角反馈和横摆率为正，右转时为负。
3. 零命令后转向和反馈回到零附近。
4. `resolved_profile.json` 中名义转向上限仍为 `0.349 rad`，动态等效证据只出现在证据区。

任一项不一致都不得进入跑车。尤其要避免固件/机械已经修正而上位机仍为 `true` 的双重反转。

## 可逆补丁（正向＝停用，反向＝启用）

<!-- steering-polarity-disable-patch:start -->
```diff
diff --git a/src/platform/rc/autoracer_rc_adapter/src/rc_vehicle_interface_node.cpp b/src/platform/rc/autoracer_rc_adapter/src/rc_vehicle_interface_node.cpp
--- a/src/platform/rc/autoracer_rc_adapter/src/rc_vehicle_interface_node.cpp
+++ b/src/platform/rc/autoracer_rc_adapter/src/rc_vehicle_interface_node.cpp
@@ -42 +42 @@
-constexpr bool kTemporaryFirmwareSteeringPolarityInversionEnabled = true;
+constexpr bool kTemporaryFirmwareSteeringPolarityInversionEnabled = false;
```
<!-- steering-polarity-disable-patch:end -->

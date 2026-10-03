# Ackermann 数学与 KinematicsSolver 契约

本页记录理想模型的库层行为，不代替实车验收。namespace 为 `lunokhod::axle_steered::ackermann`；模型路径为 `families/axle_steered/models/ackermann/`，以下路径除非另说均相对此目录。

## 支持对象与坐标

对称四轮、前轮转向、后轮驱动的理想平面无滑移模型：前后完整轮距可不同，共同后轮半径，两前轮接地点相对车体位置固定，转向轴无地面接触点偏置。不是整根前轴绕中央支点转动的模型，不覆盖不同后轮半径、多轴转向或轮胎动力学。

`Geometry` 的四个 float 字段依次为完整轴距、前完整轮距、后完整轮距、共同后轮半径，单位 m，均须有限且严格为正。前轮半径不参与当前转角及后轮角速度求解。

参考点为后轴中点；车体 +x 向前、+y 向左、+yaw 逆时针。前轮转角零位指向前方，正角朝 +y；后轮角速度正方向向前驱动。硬件适配须统一坐标、零位、方向、单位和本拍测量归属。

`axle_steered::CurvatureRequest{speed_, curvature_}` 是该参考点的有符号速度（m/s）与曲率（1/m），正曲率表示左转向意图，`wz = speed * curvature`。倒车只改变轮速与 yaw rate 的符号，不翻转前轮轮向；零速仍保留曲率构型。这不是一个可任意指定 vx、vy、wz 的请求，不提供 Twist 适配器。

## 普通转向分支

选择从直行连续进入、两前轮同向、轮向不翻转且转角严格位于 `(-pi/2, pi/2)` 的普通分支，要求 `abs(curvature) * front_track_width / 2 < 1`。等号和域外均报告，不把请求夹到边界。

该限制是当前模型分支选择，不是所有 Ackermann 机构的绝对物理极限，也不表示舵机角度、转向速率或后轮速度限制已检查。零速同样检查转向域。前轮分支不限制后轮速度符号；后轮距更宽时内侧后轮可能需要反转。

## 纯数学入口

`kinematics/kinematics.hpp` 提供 `Kinematics(Geometry)`，复制保存几何；构造只保存配置，不检查或修正尺寸。

- `inverse_kinematics(CurvatureRequest)` → `InverseOutput`：两前轮目标转角与两后轮目标角速度，字段为 steer_fl、steer_fr、drive_rl、drive_rr，单位 rad / rad/s。
- `forward_kinematics(ForwardInput)` → `ForwardOutput`：从两后轮测量推得候选 Twist，并保留两前轮测量角度。ForwardInput 是已拆包的测量数值，不是目标；完整性由外层检查。

几何依据是刚体轮点速度 `q(x,y) = (v - wz*y, wz*x)`。本项目坐标下，L 为轴距，Tf/Tr 为前后完整轮距，r 为后轮半径：

```text
steer_fl = atan2(L*k, 1-k*Tf/2)
steer_fr = atan2(L*k, 1+k*Tf/2)
drive_rl = v*(1-k*Tr/2)/r
drive_rr = v*(1+k*Tr/2)/r

u_l = r * measured_drive_rl
u_r = r * measured_drive_rr
vx = (u_l + u_r)/2
vy = 0
wz = (u_r - u_l)/Tr
```

正解的 vy=0 来自固定后轮的无侧滑约束，不是静默投影横移请求。候选 Twist 由后轮约束确定，不表示后轮传感器比前轮更可信；额外前轮约束由 KinematicsSolver 检查。完整状态还保留两前角，停车不丢掉构型。

纯数学调用不执行任何检查；调用方必须保证支持域、尺寸与浮点中间量/结果满足自身需求。当前实现使用 float 运算，不承诺任意极端输入的精度。直接包含本模型的 `kinematics/kinematics.hpp`，不提供家族聚合头，不引入 KinematicsSolver、检查或其他家族。

## KinematicsSolver 与报告

`solver/kinematics_solver.hpp` 提供 `KinematicsSolver(Geometry, ConsistencyTolerance)`；比较容差必须显式传入，不替调用方选择可信度或安全参数。

```cpp
namespace ack = lunokhod::axle_steered::ackermann;
// Illustrative numerical-test tolerances, not hardware safety recommendations.
ack::KinematicsSolver solver{{2.0f, 1.2f, 1.0f, 0.2f},
                   {1e-5f, 1e-5f, 1e-5f, 1e-5f}};
ack::AckermannFeedback measured{
    {0.5317240673f, true}, {0.4101273405f, true},
    {6.5625f, true}, {8.4375f, true},
};
auto result = solver.solve({1.5f, 0.25f}, measured, 0.01f);
// Inspect each branch's reports and optional output independently.
```

`Request = CurvatureRequest`、`Feedback = AckermannFeedback`、`Result = SolveResult`，可由现有 `ControllerCore<ack::KinematicsSolver>` 持有；不需要修改通用控制入口或引入 fixed_wheel。KinematicsSolver 持有自己的配置与一份 Kinematics，几何和容差构造时检查一次，按分支到达阶段公开缓存状态；复制、赋值和外部配置修改不会使内部配置失配。当前无重新配置接口。

`solve()` 分别执行逆解和正解，不以任一分支失败阻止另一条。请求不替代反馈，也不要求本拍反馈等于本拍新请求。当前无时间相关状态，dt 保留但不使用或校验，调用方仍负责定时与本拍归属。

逆解阶段依次为：

```text
request_status → geometry_status → steering_status → numerics_status
→ output_status → output
```

有限性按 speed、curvature 顺序报告首项；尺寸非有限优先于非正。转向域用 double 乘积判断几何分支，数值检查另外针对实际 float 公式：半轮距、前后曲率偏移、转角分子/分母、转角完全下溢或舍入至域外，以及后轮速度分子溢出、相消/乘除下溢导致非零目标完全丢失。数学上确实为零的后轮目标和零速停车保留为合法值。最终输出按前左角、前右角、后左速度、后右速度检查首个非有限字段。

正解阶段依次为：

```text
feedback_report → geometry_status → tolerance_status → steering_report
→ numerics_status → output_status → consistency_report → output
```

四轴全部报告：两个位置轴复用全库 `check_pos_axis_feedback`，两个速度轴复用 `check_vel_axis_feedback`。缺失测量优先于该轴的非有限值，任一轴缺失/非有限则不继续完整正解，不做缺轮降级。位置有限不等于转角在域内；两前角分别报告角度域或其推得曲率域外，不包裹角度。

正解数值检查针对当前后轮线速度乘积、和差溢出，以及非零量被完全下溢为零；最终 Twist 有限性复用全库检查，并检查完整输出的两个角度。常规舍入仍可能存在，数值检查不等于误差或可信度保证。

阶段 optional 为空表示未到达该阶段；输出只在本分支全部条件通过时存在。逆解 output 是理想轮端目标，正解 output 包含 Twist 与两前轮构型。失败不交付合法零值替代物；一致性失败保留数值残差及比较报告，而不交付完整状态。

## 一致性事实与显式容差

每前轮位置 y 分别为 ±Tf/2，由测量角 delta 推得：

```text
k_i = sin(delta) / (L*cos(delta) + y*sin(delta))
residual_i = -sin(delta)*(vx-wz*y) + cos(delta)*(wz*L)
```

`ConsistencyReport` 保留左右曲率（1/m）、带符号侧向速度残差（m/s），以及前轮曲率、左右滚动的三个比较结果。停车时残差为零，仍比较两前轮曲率；不会用平均角掩盖不同曲率，也不通过 wz/vx 丢掉零速构型。

`ConsistencyTolerance` 四项按声明顺序为曲率绝对/相对容差、侧向速度绝对/相对容差，均有限非负；非有限配置优先于负值报告。比较为包含等号的：

```text
abs(k_fl-k_fr) <= curvature_absolute + curvature_relative * max(abs(k_fl), abs(k_fr))
abs(residual_i) <= lateral_absolute + lateral_relative * hypot(qx_i, qy_i)
```

零容差要求精确比较，浮点构造的理论一致反馈也可能失败。容差不改变原始测量或报告数值，不证明无打滑或传感器可信；它只规定“符合当前模型”的数值判据。调用方据报告决定融合、告警、降级或停车，库不执行这些动作。

## 验证证据与未实现范围

`test_ackermann_kinematics` 覆盖转向域邻接边界、数学锚点、轮点速度独立复算、左右镜像、倒车、零速及纯正解。`test_ackermann_solver` 覆盖检查顺序、数值极值、转向/驱动冲突、零速构型冲突、四轴组合、独立请求/反馈、配置持有和 ControllerCore。`test_pos_axis_feedback` 验证全库位置轴规则。另有独立头文件/依赖门禁及纯数学、core 消费测试。

数学依据来自 [CMU 刚体轮式运动学报告](https://www.cs.cmu.edu/~alonzo/pubs/reports/WMR_Kinematics.pdf) 的无轮点偏置关系与后轴中点 Ackermann 几何；公式与测试按本库坐标独立实现。手算锚点 L=2、Tf=1.2、Tr=1、r=0.2、v=1.5、k=0.25：tan(FL)=10/17、tan(FR)=10/23、后轮角速度 105/16 与 135/16。ROS/Corke 参考代码曾核对，但未安装或执行其运行环境；不将外部程序跑通作为已完成证据，也不让 CI 依赖忽略的本机 reference 文件。

尚未实现执行器角度/速度/速率约束、可执行化、单舵机连杆映射、真实舵机命令、Twist 适配器、观测融合/降级、ROS/MCU 新宿主或实车验收。单舵机联动若能实现该理想角度对，可由未来标定适配映射；不能把两轮角度直接平均当作舵机位置，或把一个舵机位置无映射复制为两个独立轮角测量。

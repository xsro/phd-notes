# 异构多智能体论文的"实验部分"是怎么做的
### —— 兼论：只有同构实验平台时，如何把异构实验做出来

> **数据来源**：OKB-Assist 知识库（MCP 服务 `okb`，7425 篇文献，其中 4247 篇已完成 Markdown 解析）
> **检索方式**：`search_info`（题录）→ `get_toc`（章节树定位实验章节）→ `read_markdown`（精读实验/仿真章节）→ `grep_search`（限定 doc_ids 的关键词侦察）
> **覆盖语料**：heterogeneous / mixed-order / cross-domain / air-ground / UAV-UGV / UAV-USV-UUV / multi-robot 共 353 篇候选，精读实验章节 20 余篇
> **整理日期**：2026-11-15
> 文中 `[OKB #id]` 为该文献在知识库中的文档 ID，可直接 `read_markdown(id=...)` 取原文。

---

## 0. 结论先行

只记一句话：

> **异构论文的"实验"其实是在交付一条证据链——"我的控制律面对 N 个不同的被控对象都成立"；硬件是否真异构只是这条链上最贵的一环，而它可以在同构平台上用"软件可控的异构层"等价替代。**

由此得到 6 条可直接使用的判断：

| # | 结论 | 语料依据 |
|---|------|----------|
| 1 | 异构控制论文的**绝大多数只做数值仿真**；能在真实平台上跑的多是"航空+地面"这种最容易凑出来的两域组合 | 精读的 20+ 篇中，纯仿真约 2/3 [OKB [3648](https://xsro20.xyz/assist/detail/3648) [3319](https://xsro20.xyz/assist/detail/3319) [3646](https://xsro20.xyz/assist/detail/3646) [3172](https://xsro20.xyz/assist/detail/3172) [3086](https://xsro20.xyz/assist/detail/3086) [3087](https://xsro20.xyz/assist/detail/3087) [3443](https://xsro20.xyz/assist/detail/3443) [1467](https://xsro20.xyz/assist/detail/1467)] |
| 2 | 真异构硬件实验 = **不同型号机器人各买几台**，论文里的"异构"往往只体现在**每台的模型参数表**上，而不是控制律结构 | [OKB [7294](https://xsro20.xyz/assist/detail/7294)] 3×Crazyflie + 4×TurtleBot3；[OKB [3351](https://xsro20.xyz/assist/detail/3351)] 1×四旋翼 + 4×麦轮车；[OKB [820](https://xsro20.xyz/assist/detail/820)] Crazyflie + TurtleBot3 |
| 3 | **同构平台做异构实验有成熟先例**：靠"软件限制"把同一台硬件变成另一种动力学 | [OKB [2370](https://xsro20.xyz/assist/detail/2370)] "全向机器人取消横向速度 → 当差速机器人用"（原文明确这么说） |
| 4 | 最有效的理论工具是**分层/稳态映射抽象**：异构性全部塞进"低层闭环 + 稳态映射 \(h_i(u_i)\)"，上层协议对所有个体一视同仁 | [OKB [7294](https://xsro20.xyz/assist/detail/7294)] 用 \(h_i(u_i)\) 把四旋翼和差速车统一；[OKB [820](https://xsro20.xyz/assist/detail/820)] 单积分器协议 + unicycle 转换层 |
| 5 | 同构平台上**能造出来**的异构：参数、阶次、相对阶、饱和/速率、通信、感知、角色；**造不出来**的：介质差异（气/水/地）、真实欠驱动结构、真实执行器带宽 | 见 §4 表 4-1 |
| 6 | 审稿人真正会问的不是"你有几台不同型号的机器人"，而是"**你凭什么说这些个体是异构的**" ⇒ 必须交参数辨识/阶跃响应/异构↔同构消融 | 语料中只有 [OKB [4002](https://xsro20.xyz/assist/detail/4002)] 把 \(a_i(t),b_i(t)\) 的个体差异写进实验建模 |

---

## 1. 先把"异构"落到可实验的维度上

综述里异构有 6 种用法（详见同目录 `heterogeneous_models_survey.md`），但从**实验可实现性**看只有 5 个层次：

| 实验层次 | 异构维度 | 数学体现 | 同构平台可否复现 | 复现手段（语料先例） |
|---|---|---|---|---|
| L1 参数层 | 质量/惯量/阻尼/摩擦/增益 | \(A_i,B_i,C_i\) 或 \(M_i,C_i,G_i\) 数值不同 | ✅ 容易 | 加配重、换轮胎、改内环增益 [OKB [205](https://xsro20.xyz/assist/detail/205) [4002](https://xsro20.xyz/assist/detail/4002) [3648](https://xsro20.xyz/assist/detail/3648)] |
| L2 阶次层 | 一阶/二阶/高阶、mixed-order | \(n_i\) 不同 | ✅ 容易 | 换内环：速度环 ⇒ 一阶；加速度/姿态环 ⇒ 二阶 [OKB [3351](https://xsro20.xyz/assist/detail/3351) [7294](https://xsro20.xyz/assist/detail/7294)] |
| L3 约束层 | 输入饱和、速率限制、非完整约束 | 饱和函数、\(\dot x = B(\theta)u\) | ✅ 容易 | 软件限幅 [OKB [1720](https://xsro20.xyz/assist/detail/1720) [3319](https://xsro20.xyz/assist/detail/3319)]；取消横向速度 [OKB [2370](https://xsro20.xyz/assist/detail/2370)] |
| L4 信息层 | 通信拓扑/时延/丢包、感知范围/视野/噪声 | 图 \(A_{ij}\)、时延 \(\tau_{ij}\)、观测算子 | ✅ 容易（最被低估） | 拓扑切换 [OKB [2088](https://xsro20.xyz/assist/detail/2088)]；事件触发统计 [OKB [7294](https://xsro20.xyz/assist/detail/7294)]；感知半径 1.2 vs 0.25 [OKB [820](https://xsro20.xyz/assist/detail/820)] |
| L5 介质/结构层 | 气/地/水/空天；欠驱动结构；执行器物理带宽 | 模型**类别**不同 | ❌ 基本不可能 | 只能换平台或多平台联仿 [OKB [3163](https://xsro20.xyz/assist/detail/3163) [3086](https://xsro20.xyz/assist/detail/3086) [3087](https://xsro20.xyz/assist/detail/3087)] |

**这张表就是"只有同构平台怎么办"的答案骨架**：把论文要主张的异构性搬到 L1–L4，L5 用"多平台仿真 + 少量跨域实物"作为附录式证据。

---

## 2. 语料里异构论文的验证方式分布

按"实验做到了哪一层"分类（每类给出可检索的代表文献）：

| 验证方式 | 占比（本次抽检 20 篇） | 代表文献 | 典型规模 |
|---|---|---|---|
| A. 纯数值仿真（MATLAB/Simulink） | 约 60% | [3648](https://xsro20.xyz/assist/detail/3648) [3319](https://xsro20.xyz/assist/detail/3319) [3646](https://xsro20.xyz/assist/detail/3646) [3172](https://xsro20.xyz/assist/detail/3172) [3086](https://xsro20.xyz/assist/detail/3086) [3087](https://xsro20.xyz/assist/detail/3087) [3443](https://xsro20.xyz/assist/detail/3443) [1467](https://xsro20.xyz/assist/detail/1467) [4013](https://xsro20.xyz/assist/detail/4013) | 3–10 体、几十秒到 200 s |
| B. 高保真仿真（含三维引擎/飞控在环） | 约 15% | [1720](https://xsro20.xyz/assist/detail/1720) RflySim；[7294](https://xsro20.xyz/assist/detail/7294) Webots+Crazychoir；[3807](https://xsro20.xyz/assist/detail/3807) Unity ML-Agents；[2583](https://xsro20.xyz/assist/detail/2583) Simulink | 5–100 体、含 Monte-Carlo |
| C. 同构实物平台 + 软件造异构 | 约 10% | **[2370](https://xsro20.xyz/assist/detail/2370)**（全向→差速）；[2088](https://xsro20.xyz/assist/detail/2088)（拓扑设 leader/follower）；[4002](https://xsro20.xyz/assist/detail/4002)（每台 \(a_i,b_i\) 不同）；[213](https://xsro20.xyz/assist/detail/213) [3258](https://xsro20.xyz/assist/detail/3258) [1046](https://xsro20.xyz/assist/detail/1046) | 3–8 台 |
| D. 真异构实物平台 | 约 15% | **[7294](https://xsro20.xyz/assist/detail/7294)**（3 四旋翼+4 差速车）；**[3351](https://xsro20.xyz/assist/detail/3351)**（1 四旋翼+4 麦轮）；[3444](https://xsro20.xyz/assist/detail/3444)（2 UAV+2 全向）；[3163](https://xsro20.xyz/assist/detail/3163)（UAV+USV+UUV）；[664](https://xsro20.xyz/assist/detail/664)（2 无人机+2 地面车）；[3807](https://xsro20.xyz/assist/detail/3807)（Spark+Pepper+Laikago） | 4–8 台 |
| E. 软件在环 SIL / 硬件在环 HIL | 少见 | [205](https://xsro20.xyz/assist/detail/205)（Pixhawk SITL + Raspberry Pi3 + Gazebo + MAVROS）；[7391](https://xsro20.xyz/assist/detail/7391) 提及 HIL | — |

> 说明：上表比例来自对 20 篇异构控制/跨域论文的实验章节逐一核对，属于**抽检估计**而非全库统计（`read_markdown` 只能逐篇精读，无法对 7425 篇定量分类）；分类本身是可靠的，比例仅供定性参考。

**一个重要的观察**：C 类（同构平台造异构）在期刊论文里极少被**当作方法**写出来，都是"顺手一句"。原因不是做不出来，而是作者默认"读者会信"；但对**只有同构平台的课题组**，这一句恰恰是最需要写厚的地方（§6 给出写法）。

---

## 3. 四种实验套路的原文拆解

### 3.1 套路 A：真异构硬件组队 —— 贵，但叙事最省力

**[7294](https://xsro20.xyz/assist/detail/7294)（T-RO 2026，多机器人目标监控+合围）**，实验章节写得最全，可直接当模板：

- 组成：\(N=7\)，3×Crazyflie nano 四旋翼 + 4×TurtleBot3 Burger；
- 指令层不同：四旋翼发**角速率设定**（几何非线性控制器），TurtleBot 发**线/角速度**（CHOIRBOT 库）；
- 通信层不同：Crazyflie 走 `Crazyradio PA`（2.4 GHz 私有射频），TurtleBot 走 ROS 2 WiFi；
- 定位：Vicon MoCap（另一台 Win7 机器跑 Vicon Tracker），控制/算法在 Ubuntu 20.04 + ROS 2 Foxy 单工作站容器化运行；
- 异构性在**任务层**也体现：把 4 个待监控点分给空中 2 个、地面 2 个，代价权重按类别给（\(\gamma_{1,a}=1.5,\gamma_{1,g}=50,\gamma_{2,g}=20,\gamma_{3,g}=15,\gamma_{2,a}=4.0,\gamma_{3,a}=10\)）；
- 诚实的一句话："受资源限制，各机器人的通信协议节点都托管在同一台工作站上"。

**[3351](https://xsro20.xyz/assist/detail/3351)（TASE 2025，异构 UAV-UGV 弹性时变编队最优跟踪）**：把异构性直接写成**矩阵差异**，这一点非常重要：

- 平台：1 架四旋翼（PX4 v1.14.0，Kakute H7，接收 3 轴机体系加速度指令，级联控制→9 路 PWM）+ 4 台麦轮全向车（Jetson Nano 上 50 Hz 速度环 → STM32F407 200 Hz 电机环）；FZMotion 光学动捕；统一采样 \(\Delta t = 0.02\) s；
- 异构建模：UAV \(A_i=\begin{bmatrix}1 & 1\\ 0.05\Delta t & 0.05\Delta t+1\end{bmatrix}\otimes I_2,\ B_i=[0,\Delta t]^\top\otimes I_2\)（**二阶**）；UGV \(A_i=I_2,\ B_i=I_2\Delta t,\ C_i=I_2\)（**一阶**）；
- 即："异构"在实验里的落地方式 = **每台车用自己的 \(A_i,B_i,C_i\) 表**，协议本身不知道谁是飞机谁是车。

**[3444](https://xsro20.xyz/assist/detail/3444)（TASE 2025，虚拟邻居框架）**：2 架 UAV + 2 台三轮全向车，**每类机器人跑在各自的计算机上**构成分布式算力，定位系统统一给位姿，\(\Delta t=0.05\) s；UAV 用双环（位置外环+姿态内环），UGV 用轮速反解。

**[3163](https://xsro20.xyz/assist/detail/3163)（TAC 2025，空-面-潜协同探测）**：真正的三域实物：UAV（Pixhawk4 + GNSS + 视觉，30 m 高）+ USV（NVIDIA/STM32 + P360 声呐，>1 km 无线）+ UUV（USBL 水声定位，水声通信 >500 m，1 m 深）；给出域间几何约束 \(D_{AS}\le 10\) m、\(D_{SU}=20\) m。

**[664](https://xsro20.xyz/assist/detail/664)（TASE 2021）**：2×3DR Solo（ArduCopter，25 m / 35 m 两档高度，巡航 1 m/s）+ 2 台自建 Pixhawk/ArduRover 地面车；用"续航里程 \(U\) 取 (80,100) 与 (100,120)"制造资源异构。

**[3807](https://xsro20.xyz/assist/detail/3807)（非对称自博弈异构多机器人围捕）**：硬件异构靠**买不同机器人**：3 台 Spark（抓捕）+ 2 台观察 + 1 台通信 + 2 台逃逸（其中 1 台是 Pepper 人形），Laikago 四足当移动障碍；18 次随机初始化、54 个成功判据，与仿真对比做双样本 Z 检验（\(p=0.18\)）。

> **可复用经验**：A 类实验的写作公式 = 平台清单（型号+固件+指令接口+采样率）+ 定位系统 + 通信方式 + **每台的模型/参数表** + 一张同框照片 + 一条轨迹俯视图。

### 3.2 套路 B：同构硬件 + 软件造异构 —— 本文重点

**[2370](https://xsro20.xyz/assist/detail/2370)（Autonomous Robots 2021，异构多智能体鲁棒环绕）**，原文一句顶一万句：

> "The three agents are omnidirectional robots, however, **the second follower behaves as a differential-drive robot by cancelling the lateral velocity**."

- 硬件：3 台全向机器人（Dynamixel AX-12W + LPC1768 + HC-05 蓝牙）；
- 异构的制造：**只改软件**——对 1 台机器人把机体系横向速度置零，它就从"全向"退化成"差速非完整"，于是三台机器人在**运动学类别**上真的不同；
- 定位：Vicon（6×Bonita + 4×Vero），8×8 m，控制周期 117 ms，分辨率 0.5 mm；控制器参数按个体分别给（\(K_{\theta_1}=50,\ K_{\theta_2}=0.3\)）。

**[2088](https://xsro20.xyz/assist/detail/2088)（IEEE/CAA JAS 2021，合围控制理论与实验）**：8 台全向轮机器人（UWB 5 cm CEP、10 Hz、STM32F407、MPU6050、NRF24L01、Python 3.7 上位机），关键句：

> "The robot **can be set as a leader or follower by setting the communication topology**."

即：同一批硬件通过**拓扑/角色配置**产生"领导者—跟随者"异构，所有机器人共用一阶积分器模型——这是最省事但**最弱**的异构（角色异构），写论文时不能拿它支撑动力学异构的结论。

**[4002](https://xsro20.xyz/assist/detail/4002)（TASE，输出反馈二分编队）**：6 台同型号 UGV，但每台的 \(A_i(t),B_i(t)\) **个体不同**，其中 \(a_i(t)\) 被显式解释为"阻尼、摩擦、未建模运动响应"的在线学习参数。这是"同构硬件 + 参数异构"的标准写法：**硬件一样，辨识出来的参数不一样**。

**[213](https://xsro20.xyz/assist/detail/213) / [3258](https://xsro20.xyz/assist/detail/3258) / [1046](https://xsro20.xyz/assist/detail/1046)**：分别是 5 架四旋翼（6×6 m 室内、8 相机 MoCap、MATLAB/Simulink 上位机）、ICSBOT 微型车群（ArUco 定位、UDP 汇总、30 Hz 本地 QP、RMSE 6–9 mm）、mighty-ant 平台——都是**同构平台做多机实验**的写法样板（可借用其平台描述与指标口径，但本身不构成异构证据）。

### 3.3 套路 C：仿真里"写死"异构模型 —— 最便宜，也最容易被质疑

**[3648](https://xsro20.xyz/assist/detail/3648)（TCAS-I 2026，异构 UAV/UGV 合围）**"异构系统仿真设置"一节是所有仿真型论文的模板：

- 3 UAV + 3 UGV；质量 1.5 kg vs 3 kg；
- 自驾仪时间常数 \((\tau_\theta,\tau_\psi,\tau_\phi)=(0.15,0.25,0.12)\)；
- **扰动类别不同**：UGV 受常值扰动、UAV 受正弦扰动（\(D_d^i=\begin{bmatrix}0&w\\-w&0\end{bmatrix}, w=0.8\)）；
- **观测器增益分域给**：\(L_{UAV}\ne L_{UGV}\)（两个 6×2 矩阵显式列出）。

**[3319](https://xsro20.xyz/assist/detail/3319)（Automatica 2024，饱和编队包含）** 的异构定义是"状态矩阵与控制矩阵不同"，但验证只有 `4. Simulation results`——典型的"异构写在模型里、验证止于 MATLAB"。

**[1720](https://xsro20.xyz/assist/detail/1720)（AST 2026，四旋翼自组织合围）**：数值仿真 + **RflySim** 半物理可视化（5 架四旋翼 + 1 台地面车目标、执行器饱和），属于"B 类高保真仿真"里成本最低的一档。

### 3.4 套路 D：验证链（数值 → 高保真 → SIL/HIL → 实物）

**[205](https://xsro20.xyz/assist/detail/205)（Robotics and Autonomous Systems 2021，异构空中机器人队 \(H_\infty\) 编队）** 是"没有真机也能做硬件相关验证"的范本：

1. 500 次 Monte-Carlo（机体重量不确定性 ±30%、平移/旋转阻尼不确定性 ±50%，参数表逐项列出），统计 IADU 指标与网络拓扑（三角/矩形/五边/六边）的关系；
2. **SIL**：Pixhawk 开源飞控的 SITL + Raspberry Pi 3 + Gazebo + MAVROS，把算法跑在真实机载算力的处理器上，再看空间编队性能。

**[7294](https://xsro20.xyz/assist/detail/7294)** 的验证链：Webots/Crazychoir 虚拟实验（含 50 次/参数的 Monte-Carlo，扫 \(\lambda\) 与 \(N\)）→ 实物 7 台；**[3807](https://xsro20.xyz/assist/detail/3807)**：Unity ML-Agents（每类机器人的能力按实物建模 + 域随机化）→ 室内 18 次重复 → 室外。

---

## 4. 只有同构平台时：8 种可落地的"造异构"手段

> 本节是全文的操作核心。每种手段给出：原理 → 具体做法 → 造出的异构维度 → 语料先例 → 审稿风险。

### 4.1 手段 1：换内环 —— 制造"阶次异构"（最推荐）

- **原理**：论文里的"一阶/二阶/mixed-order"通常指**位置环的阶次**，而位置环阶次由你喂给机器人的指令决定。
- **做法**：
  - 位置→**速度**指令（机器人自带速度环/PID）⇒ 近似**一阶积分器** \(\dot p_i=u_i\)（[820](https://xsro20.xyz/assist/detail/820) 的 Crazyflie、[2088](https://xsro20.xyz/assist/detail/2088) 的 UWB 车都是这么用的）；
  - 位置→**加速度/姿态**指令（级联双环）⇒ **二阶** \(\ddot p_i=u_i\)（[3351](https://xsro20.xyz/assist/detail/3351) 的四旋翼）；
  - 位置→加速度→再串一个**一阶执行器滞后/积分器** \((1/(\tau s+1))\) 或再加一层积分 ⇒ **三阶/高阶**，用于 mixed-order 论文。
- **造出的异构维度**：L2（阶次）、部分 L1（带宽）。
- **语料先例**：[3351](https://xsro20.xyz/assist/detail/3351)（UAV 二阶 vs UGV 一阶，同一套协议）、[7294](https://xsro20.xyz/assist/detail/7294)（\(h_i(u_i)\) 稳态映射）。
- **审稿风险**：低。只要在表里写清"个体 \(i\) 的闭环等效模型与辨识方法"，这就是真正的阶次异构。
- **注意**：一阶近似要求内环带宽 ≫ 外环带宽（[2088](https://xsro20.xyz/assist/detail/2088) 明确以"加速过程短可忽略"为由用一阶模型），所以要**报告内环带宽与外环带宽之比**。

### 4.2 手段 2：软件限幅 —— 制造"约束/饱和异构"

- **做法**：给不同个体设不同的 \(|u|\le u_i^{max}\)、\(|\dot u|\le \dot u_i^{max}\)、死区、量化步长（[4113](https://xsro20.xyz/assist/detail/4113) 就是量化异构）；四旋翼还可以给不同的**推力降额**（等效最大加速度不同）。
- **先例**：[1720](https://xsro20.xyz/assist/detail/1720)（执行器饱和）、[3319](https://xsro20.xyz/assist/detail/3319)（饱和编队包含）、[4113](https://xsro20.xyz/assist/detail/4113)（量化瓶颈）。
- **用途**：验证"饱和/量化下的异构协议"最经济，且**几乎不可能被质疑造假**。

### 4.3 手段 3：取消自由度 —— 制造"非完整/欠驱动异构"（[2370](https://xsro20.xyz/assist/detail/2370) 的做法）

- **做法**：全向底盘/麦轮车/全向无人机（若平台支持）把机体系横向速度强制置 0、或锁定偏航，即退化为差速/独轮车模型。
- **先例**：[2370](https://xsro20.xyz/assist/detail/2370) 原文（"cancelling the lateral velocity"）。
- **可扩展**：把 1 台车的偏航锁死 ⇒ 相对阶从 2 变 1；把 1 台四旋翼的偏航通道锁死并降级为"位置-速度"控制 ⇒ 近似"平面运动体"。
- **风险**：需要说明"这是一种**行为等价**实现（behavioral emulation），不是真实欠驱动结构"，并给出等效性验证（对比同一指令下真差速车与模拟车的阶跃响应）。

### 4.4 手段 4：加配重 / 换件 —— 制造"参数异构"（最容易被接受）

- **做法**：同一型号机器人上挂不同质量负载（如 0%/20%/40% 额定载重）、换不同摩擦系数的轮胎、不同电池电压、不同桨叶；然后把质量/惯量/阻尼**辨识出来填表**。
- **先例**：[205](https://xsro20.xyz/assist/detail/205)（±30% 重量、±50% 阻尼不确定性）、[4002](https://xsro20.xyz/assist/detail/4002)（\(a_i(t)\) 代表阻尼与摩擦）、[3648](https://xsro20.xyz/assist/detail/3648)（1.5 kg vs 3 kg）。
- **关键**：必须给出**辨识结果**（附表：个体 / 质量 / 阻尼 / 时滞 / 带宽 / 饱和限），否则"参数异构"只是自我宣称。

### 4.5 手段 5：注入通信异构 —— 最被低估的一维

- **做法**：在 ROS 2 层给不同个体的订阅加人工时延（`rclcpp` timer / `tc netem` 或中间转发节点）、随机丢包、降频（如 10/20/50 Hz 混用）、切换拓扑、把部分链路设为单向（有向图）。
- **先例**：[2088](https://xsro20.xyz/assist/detail/2088)（拓扑可配置 ⇒ leader/follower 随时重设）、[7294](https://xsro20.xyz/assist/detail/7294)（事件触发通信事件统计图，可作为"通信异构"的量化证据）、[3817](https://xsro20.xyz/assist/detail/3817)/[1251](https://xsro20.xyz/assist/detail/1251)（DoS/攻击下的通信异构）。
- **价值**：异构控制论文的**通信资源异构**维度几乎没人做实物，同构平台做这个是"低投入高回报"的差异化点。

### 4.6 手段 6：制造感知异构

- **做法**：给不同个体不同的感知半径（[820](https://xsro20.xyz/assist/detail/820) 用 1.2 vs 0.25 的对比）、不同视野角、不同采样率/噪声水平、给部分个体"遮挡"（视野内盲区）。
- **先例**：[820](https://xsro20.xyz/assist/detail/820)（"异构感知能力"的空气-地面覆盖控制，仿真里显式设 1.2/0.25/通信 1.8 的半径）。
- **注意**：感知异构在实物上最容易量化（统计有效观测率），建议作为**主打的第二条异构维度**。

### 4.7 手段 7：角色/任务异构 —— 只能当"辅助维度"

- **做法**：同一批硬件，通过拓扑/参数把个体设为 leader/follower（[2088](https://xsro20.xyz/assist/detail/2088)）、不同期望间距/队形（[2583](https://xsro20.xyz/assist/detail/2583) 用 4 台完全相同的足球机器人，异构性体现在"任意期望间距"与目标被 Turtlebot 拖着走）、不同代价权重（[7294](https://xsro20.xyz/assist/detail/7294) 分域给 \(\gamma\)）。
- **警告**：这类异构**不能**用来支撑动力学异构的结论；语料里有论文把"不同期望间距"称异构（[2583](https://xsro20.xyz/assist/detail/2583)），写综述时要把它归到"构型/任务异构"。

### 4.8 手段 8：混合虚实（\(n\) 台实物 + \(m\) 台虚拟）—— 规模化的唯一现实路径

- **做法**：实物机器人与仿真个体**共用同一个话题/协议**（ROS 2 下把 Gazebo/Webots 个体桥接进同一 DDS 域），虚拟个体用真机的 \(A_i,B_i\) 表；虚拟个体可以**故意设成不同机型**（固定翼、USV），从而在"只有四旋翼"的条件下造出**跨域异构**。
- **先例**：[7294](https://xsro20.xyz/assist/detail/7294) 的 Webots+Crazychoir 虚拟实验与实物实验**同一套 ROS 2 栈**；[205](https://xsro20.xyz/assist/detail/205) 的 SIL（算法跑在 Raspberry Pi 上）；[664](https://xsro20.xyz/assist/detail/664) 用"仿真画出的分段线特征 + 真实场地"做 proof-of-concept。
- **写作口径**：必须明确"混合实验"的边界（哪几台是实物、虚拟个体是否参与闭环、时钟如何同步），否则会被质疑"这不是真实实验"。

### 表 4-1 手段 × 异构维度 × 可接受度

| 手段 | 参数 | 阶次 | 约束/饱和 | 通信 | 感知 | 角色 | 介质/结构 | 审稿接受度 |
|---|---|---|---|---|---|---|---|---|
| 1 换内环（速度/加速度/加积分） | ○ | ✅ | ○ | | | | △（仅"等效"） | 高 |
| 2 软件限幅/量化/降额 | ○ | | ✅ | | | | | 高 |
| 3 取消横向速度/锁偏航 | | ✅ | ✅ | | | | △ | 中高（需等效性验证） |
| 4 配重/换件 + 辨识 | ✅ | ○ | | | | | | 高 |
| 5 时延/丢包/降频/切换拓扑 | | | | ✅ | | | | 高 |
| 6 感知半径/视野/噪声 | | | | | ✅ | | | 高 |
| 7 拓扑设 leader/follower、改权重 | | | | ○ | | ✅ | | 低（只能辅助） |
| 8 混合虚实（虚拟个体换机型） | ✅ | ✅ | ✅ | ✅ | ✅ | ✅ | △ | 中（需写清边界） |

✅=可作为主证据；○=可作为辅助；△=只能称"行为等价/等效"，不能称真实结构异构。

---

## 5. 为什么"分层"是同构平台做异构实验的理论依据

三篇文献串起来就是完整论证：

1. **[7294](https://xsro20.xyz/assist/detail/7294) 的稳态映射抽象**：把每个机器人写成"低层闭环 + 稳态映射 \(h_i(u_i)\)"。四旋翼取 \(h_i(u_i)=[u_i^\top, z_i^{static}, 0_3^\top,0_3^\top]^\top\)（位置=设定点+定高），差速车取 \(h_i(u_i)=[u_i^\top,0]^\top\)（位姿跟随）。**协议只看到 \(h_i\)，异构性全在 \(h_i\) 和低层里。**
2. **[820](https://xsro20.xyz/assist/detail/820) 的转换层**：同一套单积分器协议，对 Crazyflie 直接给速度（\(g_1,g_2,g_w\)），对 TurtleBot 用 \(\nu_j=g_5[\cos\theta_j,\sin\theta_j]u_j\)、\(\omega_j=g_6\arctan(\cdot)\) 转成独轮车输入（\(g_5=0.2,g_6=0.4\)）。**同一协议 + 不同转换层 = 异构落地。**
3. **[3351](https://xsro20.xyz/assist/detail/3351) 的矩阵差异化**：异构性显式写成每台的 \((A_i,B_i,C_i)\)（二阶 vs 一阶），实验里通过"四旋翼级联环 / 麦轮车速度环"实现。

⇒ **工程推论**：在只有同构平台时，只要你能给每台机器人配一个**可独立配置的低层闭环**（速度环/加速度环/加滞后/加限幅），并写出对应的 \(h_i\)，你就在系统层面**真的**构造了异构多智能体系统。这不是取巧，正是这些论文的实现方式。

---

## 6. 实验设计清单（可直接抄进论文的"实验设置"）

### 6.1 异构性声明表（必须先出现）

| 个体 | 平台 | 指令接口 | 等效模型 | 阶次 | 关键参数（辨识值） | 饱和/速率 | 通信（周期/时延） | 感知 |
|---|---|---|---|---|---|---|---|---|
| [1](https://xsro20.xyz/assist/detail/1) | 四旋翼 A | 角速率 | 二阶 | 2 | m=…，带宽… | 推力 100% | WiFi 50 Hz / 20 ms | 全向视觉 1.2 m |
| [2](https://xsro20.xyz/assist/detail/2) | 四旋翼 A | 速度 | 一阶（内环 PID） | 1 | 等效时间常数… | 速度 0.5 m/s | WiFi 50 Hz / 80 ms | 1.2 m |
| [3](https://xsro20.xyz/assist/detail/3) | 四旋翼 A | 加速度+滞后 | 三阶 | 3 | τ=0.15 s | 降额 60% | 20 Hz | 视野 120° |

> 这张表是"异构实验"的核心交付物。**没有它，实验就只是"多机实验"。**

### 6.2 证据三件套

1. **辨识**：每台做一次阶跃/脉冲响应，给出上升时间、带宽、时滞、饱和限；画在同一张图上（曲线明显不同 = 异构的实证）。
2. **消融（heterogeneity ablation）**：把所有个体参数设成一致，重跑同一任务 ⇒ 若你的算法在异构下有优势、在"伪同构"下优势消失，则异构处理能力被证明。语料里 [820](https://xsro20.xyz/assist/detail/820) 用"4 组不同覆盖方案"、[205](https://xsro20.xyz/assist/detail/205) 用 500 次参数随机化做了等价的事。
3. **最差个体指标**：报告 \(\max_i\)（或 top-3）的稳态误差、收敛时间、触发次数，而不是平均值——异构问题的价值全在 worst-case。

### 6.3 指标与统计

- 收敛时间、稳态误差带（±\(x\) m）、事件触发次数/机器人（[7294](https://xsro20.xyz/assist/detail/7294)）、通信量、成功率（[3807](https://xsro20.xyz/assist/detail/3807) 的 54 个判据 + Z 检验）、RMSE（[3258](https://xsro20.xyz/assist/detail/3258) 的 6–9 mm）；
- 重复次数：Monte-Carlo 至少 20–50 次/参数点（[7294](https://xsro20.xyz/assist/detail/7294) 用 50 次；[205](https://xsro20.xyz/assist/detail/205) 用 500 次并用样本增量证明统计收敛在 5% 以内）；
- 拓扑：随机 Erdős–Rényi（[7294](https://xsro20.xyz/assist/detail/7294) \(p=0.5\)）或多组固定拓扑（[3351](https://xsro20.xyz/assist/detail/3351) 两张有向图）。

### 6.4 平台记录（避免被质疑"不是真实验"）

记录：定位系统型号与频率（Vicon 100 Hz / FZMotion 10 ms / UWB 10 Hz、5 cm CEP）、控制周期（[3351](https://xsro20.xyz/assist/detail/3351) 20 ms、[3444](https://xsro20.xyz/assist/detail/3444) 50 ms、[2370](https://xsro20.xyz/assist/detail/2370) 117 ms、[3258](https://xsro20.xyz/assist/detail/3258) 30 Hz）、时钟同步方式、急停机制、视频链接。

---

## 7. 一份"只有同构四旋翼平台"的落地方案（示例）

> 假设条件：\(N=6\) 台同型号四旋翼 + 光学动捕 + 一台跑控制的地面站（与 [7294](https://xsro20.xyz/assist/detail/7294)/[3351](https://xsro20.xyz/assist/detail/3351) 的配置同量级）。

**异构体设计（3 个"种姓"，用软件区分）**

| 类 | 数量 | 实现方式 | 等效模型 | 所属异构维度 |
|---|---|---|---|---|
| A | 2 | 标准级联双环，位置→加速度指令 | \(\ddot p=u\)（二阶） | — |
| B | 2 | 位置→**速度**指令（内环 PID 自带），内环带宽降 5× | \(\dot p=u\)（一阶） | 阶次异构 |
| C | 2 | 在 A 的基础上：一阶执行器滞后 \(\tau=0.15\) s + 推力降额到 60% + 配重 30% + 通信降频 20 Hz、时延 80 ms | 三阶 + 饱和 + 参数 | 阶次+约束+参数+通信 |

**实验矩阵**

| 编号 | 目的 | 设置 | 期望证据 |
|---|---|---|---|
| E1 | 异构性实证 | 三类各做阶跃 | 三组响应曲线显著不同（附辨识表） |
| E2 | 主实验 | A+B+C 混合完成围捕/编队任务 | 收敛、最差个体误差、触发次数 |
| E3 | 消融（伪同构） | 全部设为 A 类参数 | 你的算法优势缩小 ⇒ 证明异构处理有效 |
| E4 | 规模扩展 | 3 台实物 + 3 台 Webots/PX4 SITL 虚拟个体（同一 ROS 2 域，虚拟个体设为固定翼/USV 参数） | 跨域异构的近似验证 |
| E5 | 鲁棒性 | 随机拓扑 + 随机时延 + 随机扰动类别（常值 vs 正弦，仿 [3648](https://xsro20.xyz/assist/detail/3648)） | Monte-Carlo 20–50 次统计 |

**写作模板（一句话）**：
> "为在统一硬件上构造可复现的异构性，我们将个体分为三类：A 类采用位置-加速度级联环（等效二阶积分器），B 类改为位置-速度环（等效一阶，内环带宽 5 倍于外环），C 类在 A 类基础上引入 0.15 s 执行器滞后、60% 推力降额、30% 配重及 20 Hz/80 ms 的通信降级（等效三阶且饱和）。各类的辨识结果见表 X，图 Y 显示三类的阶跃响应在上升时间上相差 3.2 倍、8.7 倍，构成实验层面的异构性。"

---

## 8. 语料里的坑（写综述/做实验都要注意）

| 坑 | 表现 | 反例/正例 |
|---|---|---|
| 把"任务异构"当"动力学异构" | 期望间距/目标点不同就宣称异构 | [2583](https://xsro20.xyz/assist/detail/2583)（4 台相同足球机器人）——实为构型异构 |
| 只在仿真里改参数就宣称"异构系统" | 质量、扰动不同 ⇒ 只是参数异构 | [3648](https://xsro20.xyz/assist/detail/3648) 明确定位为"异构系统仿真"，没有越界宣称 |
| mixed-order 论文几乎没有真实 mixed-order 硬件 | 一阶/二阶混合只出现在数值仿真 | [3319](https://xsro20.xyz/assist/detail/3319) [3646](https://xsro20.xyz/assist/detail/3646) 等 |
| "分布式"实为单机集中计算 | 所有协议节点跑在一台工作站 | [7294](https://xsro20.xyz/assist/detail/7294) 自己承认；[3258](https://xsro20.xyz/assist/detail/3258) 用"host 转发局部信息"的技巧来逼近分布式 |
| 同构平台但控制器参数也相同 | 实验里其实**没有异构** | 需按 §6.1 逐个体给出参数 |
| 一阶近似不成立 | 内环带宽不够 | [2088](https://xsro20.xyz/assist/detail/2088) 明确论证"加速过程短可忽略"才用一阶 |

---

## 9. 文献索引（按实验类型）

| OKB ID | 标题（简） | 异构维度 | 验证方式 | 关键做法 |
|---|---|---|---|---|
| [7294](https://xsro20.xyz/assist/detail/7294) | Multirobot Target Monitoring and Encirclement（T-RO 26） | 模型类别+能力 | 实物 3 四旋翼+4 差速车 | \(h_i(u_i)\) 稳态映射统一异构；Webots 虚拟 + MC 50 次 |
| [3351](https://xsro20.xyz/assist/detail/3351) | Resilient TV Formation Optimal Tracking（TASE 25） | 阶次+参数 | 实物 1 UAV+4 麦轮 | 每台 \((A_i,B_i,C_i)\)；UAV 二阶 / UGV 一阶 |
| [3444](https://xsro20.xyz/assist/detail/3444) | Leader-Following Formation, Virtual Neighbor（TASE 25） | 模型类别 | 实物 2 UAV+2 全向 | 分类别分布式算力；双环 vs 轮速反解 |
| [3163](https://xsro20.xyz/assist/detail/3163) | Aerial–Surface–Underwater Tracking（TAC 25） | 介质/结构 | 实物 UAV+USV+UUV | 三套通信/定位体制；域间几何约束 |
| [664](https://xsro20.xyz/assist/detail/664) | Visibility-Based Persistent Monitoring（TASE 21） | 介质+资源 | 实物 2 无人机+2 地面车 | 续航里程不同；Google Earth 轨迹回放 |
| [3807](https://xsro20.xyz/assist/detail/3807) | Asymmetric Self-Play Heterogeneous Multirobot Catching | 形态+能力 | 实物 Spark/Pepper/Laikago | Unity 按实物能力建模 + 18 次重复 + Z 检验 |
| [820](https://xsro20.xyz/assist/detail/820) | Air–Ground Coverage, Heterogeneous Sensing（TASE 26） | 感知+模型类别 | 实物 Crazyflie+TurtleBot3 | 单积分器协议 + unicycle 转换层；感知半径 1.2 vs 0.25 |
| [2370](https://xsro20.xyz/assist/detail/2370) | Robust Circumnavigation of Heterogeneous MAS（Auton. Robots 21） | 运动学类别 | 实物 3 全向车 | **取消横向速度 ⇒ 差速**；Vicon 117 ms |
| [2088](https://xsro20.xyz/assist/detail/2088) | Theory & Experiments on Enclosing Control（JAS 21） | 角色 | 实物 8 全向车 | 拓扑配置 leader/follower；UWB 5 cm |
| [4002](https://xsro20.xyz/assist/detail/4002) | Output-Feedback Bipartite Formation（TASE） | 参数 | 实物 6 UGV | 每台 \(a_i(t),b_i(t)\)（阻尼/摩擦） |
| [213](https://xsro20.xyz/assist/detail/213) | Fully Distributed Swarm Games（TASE 26） | —（同构） | 实物 5 四旋翼 | 6×6 m、8 相机、Simulink 上位机 |
| [3258](https://xsro20.xyz/assist/detail/3258) | Safety-Critical Fixed-Time Formation（TMech 26） | —（同构） | 实物 ICSBOT 群 | ArUco + host 转发局部信息（近似分布式） |
| [921](https://xsro20.xyz/assist/detail/921) | UWB Mobile Anchors（TASE 26） | —（非完整） | 实物 Pioneer 3-AT | ROS Noetic；室内外；独轮车"hand point"模型 |
| [3648](https://xsro20.xyz/assist/detail/3648) | Heterogeneous UAV/UGV Encirclement（TCAS-I 26） | 参数+扰动 | 纯仿真 | 质量/时间常数/扰动类别/增益分域 |
| [3319](https://xsro20.xyz/assist/detail/3319) | Saturated Formation Containment（Automatica 24） | 参数（\(A_i,B_i\)） | 纯仿真 | 异构定义 = 状态/控制矩阵不同 |
| [1720](https://xsro20.xyz/assist/detail/1720) | Self-Organizing Fencing of Quadrotor Swarms（AST 26） | 约束 | 仿真 + RflySim | 执行器饱和 |
| [205](https://xsro20.xyz/assist/detail/205) | Output-Feedback \(H_\infty\) Formation, Aerial Team（RAS 21） | 参数不确定性 | Monte-Carlo + **SIL** | Pixhawk SITL + RPi3 + Gazebo + MAVROS；±30%/±50% 不确定性 |
| [2583](https://xsro20.xyz/assist/detail/2583) | Distributed Circumnavigation, Arbitrary Spacings（JIRS 18） | 构型/任务 | 仿真 + 实物足球机器人 | 4 台相同机器人，任意期望间距 |

---

## 附录：本次调研的可复现检索路径

```text
# 1) 题录侦察（search_info 对多词查询是 AND 语义，术语要拆开）
search_info(query="heterogeneous", limit=20, offset=0..80)
search_info(query="heterogeneous multi-agent system", limit=40)
search_info(query="air-ground" / "cross-domain" / "multi-robot" / "swarm")

# 2) 章节定位（关键一步：先看有没有 "EXPERIMENT/EXPERIMENTAL/SIMULATION/PLATFORM" 级别的标题）
get_toc(id=...)   # 过滤标题里含 experim|simulat|platform|testbed|validat

# 3) 精读实验章节（section 参数对标题匹配较严，建议用 line_start/line_count 精确切）
read_markdown(id=7294, line_start=535, line_count=22)   # 实物异构机队
read_markdown(id=2370, line_start=636, line_count=30)   # 全向→差速的"造异构"
read_markdown(id=3351, line_start=417, line_count=70)   # UAV/UGV 的 A_i,B_i,C_i
read_markdown(id=3648, line_start=506, line_count=50)   # 仿真里的异构设置

# 4) 语料级侦察（grep 对 doc_ids 分组很有效，一次查多个术语）
grep_search(query="experimental platform", doc_ids="<候选集>", limit=15)
grep_search(query="homogeneous" / "identical robots" / "different parameters", doc_ids="...")
grep_search(query="Gazebo" / "Webots" / "RflySim" / "Unity" / "Crazyswarm" / "Vicon" / "UWB", doc_ids="...")
```

**已知工具特性（便于后续复现）**：
- `search_info` 多词查询为 AND，命中率为 0 时应减少词数；
- `grep_search` 按文档 ID 升序返回、每个文档最多一条摘要，需配 `start_after_id` 翻页；
- `read_markdown` 的 `section=` 对标题的匹配较严格（大小写/编号敏感），失败时改用 `get_toc` + `line_start`。

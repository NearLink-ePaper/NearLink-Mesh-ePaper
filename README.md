<p align="center">
  <img src="https://img.shields.io/badge/Platform-BearPi--Pico%20H3863-blue?style=for-the-badge&logo=hisilicon" alt="Platform"/>
  <img src="https://img.shields.io/badge/Protocol-SparkLink%20SLE-00b96b?style=for-the-badge" alt="Protocol"/>
  <img src="https://img.shields.io/badge/Routing-DV%20Mesh-orange?style=for-the-badge" alt="Routing"/>
  <img src="https://img.shields.io/badge/License-Apache%202.0-lightgrey?style=for-the-badge" alt="License"/>
  <img src="https://img.shields.io/badge/Language-C%20%7C%20Kotlin-yellowgreen?style=for-the-badge" alt="Language"/>
  <img src="https://img.shields.io/badge/OS-LiteOS-red?style=for-the-badge" alt="OS"/>
  <img src="https://img.shields.io/badge/Radio-BLE%205.0%20%2B%20SLE%202M-purple?style=for-the-badge" alt="Radio"/>
  <img src="https://img.shields.io/badge/ePaper-7.3''%20800×480%206Color-teal?style=for-the-badge" alt="ePaper"/>
</p>

<h1 align="center">🌐 SLE Mesh — 星闪多跳自组网多媒体图传系统</h1>

<p align="center">
  <b>首个基于 HiSilicon H3863 的 SparkLink (NearLink) SLE Mesh 开源协议栈实现</b><br>
  手机/PC ←BLE/WiFi→ 网关 ←SLE Mesh 多跳→ 中继 ←SLE→ 7.3 寸六色电子墨水屏
</p>

<p align="center">
  <a href="#-快速开始">快速开始</a> •
  <a href="#-系统架构">架构</a> •
  <a href="#-核心特性">特性</a> •
  <a href="#-核心创新点">创新点</a> •
  <a href="#-与主流-mesh-网络技术对比">Mesh 对比</a> •
  <a href="#-配置指南">配置</a> •
  <a href="#-技术文档">文档</a> •
  <a href="#-性能数据">性能</a> •
  <a href="#-常见问题">FAQ</a> •
  <a href="#-contributing">Contributing</a>
</p>

---

## 📖 项目简介

**SLE Mesh** 是运行在 [BearPi-Pico H3863](https://gitee.com/bearpi/bearpi-pico_h3863) 开发板上的**星闪 (SparkLink/NearLink) 多跳 Mesh 自组网图传系统**，从零自主设计并实现了完整的四层 Mesh 协议栈（传输层→路由层→协议层→应用层），可在多块开发板之间**上电自动扫描、建连、组网**，实现**手机/PC 通过 BLE 或 WiFi 远程控制多块电子墨水屏显示图片**，支持 **1bpp 黑白 / RLE 压缩 / JPEG 六色抖动**三种图像编码格式，并支持**一键组播同步**到最多 16 块屏幕。

> **🎯 一句话概括：** 手机/PC 发图 → BLE/WiFi 到网关 → SLE Mesh 多跳中继 → 多块 7.3 寸六色墨水屏同步刷新

<details>
<summary><b>English Summary</b></summary>

**SLE Mesh** is the **first open-source multi-hop Mesh networking stack** built on top of HiSilicon H3863's SparkLink (NearLink) SLE radio. The project implements a complete four-layer self-designed protocol stack (Transport → Routing → Protocol → Application) that enables phones or PCs to send images over BLE or WiFi to a gateway node, which then routes them via a self-organizing SLE Mesh to one or more 7.3-inch 6-color e-ink displays.

**Key highlights:**
- **Proactive DV (Distance Vector) routing** with HELLO-based 2-hop learning and poison reverse — zero route discovery delay

**Key Features:**
- **Proactive DV routing** with HELLO-based 2-hop learning, poison reverse, and fast link-break convergence
- **Tree-topology auto-formation** with GW_CLAIM protocol and layer-cascade activation
- **AIMD congestion control** with hop-count adaptive parameters and slow-start (ssthresh)
- **Window-based bulk transfer** (max window 80) with bitmap-based selective retransmission
- **Turbo mode** — dynamic SLE connection interval adjustment (50ms → 10ms)
- **Multicast v3** — simultaneous delivery to up to 16 nodes with per-node bitmap repair
- **Pull-based neighbor repair (v4)** — receivers request missing packets from nearby nodes
- **Triple image codecs** — RAW 1bpp, RLE compression (50–80% reduction), JPEG with Floyd-Steinberg 6-color dithering
- **WiFi SoftAP + TCP Socket** — PC-side high-throughput image injection
- **Network self-healing** — partition detection, zombie cleanup, conn_id conflict mitigation
- **Zero-config deployment** — all nodes run identical firmware, roles auto-negotiated at runtime
- **Companion Android/Qt App** — [MeshGateway App](https://github.com/time2024/MeshGatewayAPP) with interactive crop, 6-color preview, multicast UI, and topology visualization

</details>

### 为什么做这个项目？

| 痛点 | 本项目的解决方案 |
|------|---------------|
| **星闪 (NearLink) 无开源 Mesh 实现** | 从零自研完整四层 Mesh 协议栈，填补星闪生态的 Mesh 组网空白 |
| **官方 SDK 仅支持点对点通信** | 实现多跳路由（主动式距离向量 DV）、树形拓扑自构建、组播广播等完整组网能力 |
| **嵌入式资源受限** | 在 ~143KB 堆内存中实现流式 JPEG 解码 + Mesh 协议栈 + 96KB 图传缓冲 |
| **无线图传可靠性差** | 自研 AIMD 流控 + CHECKPOINT 机制 + 位图精确补包，保证 100% 传输完整性 |
| **多屏同步难以实现** | 组播 v3 协议支持一次广播最多 16 节点同步接收，位图独立补包 |

### 适合谁？

| 人群 | 收获 |
|------|------|
| 🎓 在校学生 / 大创项目 | 完整的嵌入式 + 无线协议栈 + 图像处理全链路工程实践 |
| 📡 星闪/NearLink 开发者 | 目前唯一开源的 SLE Mesh 协议栈参考实现 |
| 🔧 嵌入式 Mesh 研究者 | DV 路由 + 树形拓扑 + AIMD 流控 + 网络自愈 + 多角色管理完整实现 |
| 📱 BLE/IoT 应用开发者 | BLE+WiFi 双入口网关设计模式 + Kotlin/Compose 配套 App |
| 🖥️ 电子墨水屏开发者 | 7.3 寸六色 ePaper 驱动 + 流式 JPEG 解码 + Floyd-Steinberg 抖动 |

---

## ✨ 核心特性

<table>
<tr>
<td width="50%">

**🔗 Mesh 自组网协议栈**
- 上电自动扫描、建连、组网，**零配置部署**——所有节点烧同一固件
- 自研**主动式距离向量 (DV) 路由**，支持星形、线性、树形、混合等**任意拓扑**
- HELLO 心跳 + **2-hop 主动路由学习** + **毒性逆转 (Poison Reverse)** 防环路，TTL=15 支持深层网络
- **树形拓扑自构建**：GW_CLAIM 协议 (0xFC) + 层级级联激活
- **三维僵尸检测**（RX 超时 + 发送失败 + 单向检测）+ 链路断裂快速收敛
- 256 条帧去重缓存 + 广播限速 (20帧/s) 防洪泛风暴
- 128 条路由表 + **EFUSE Die-ID 自动地址分配**，免烧录地址，支持 65,533 节点地址空间

</td>
<td width="50%">

**📡 BLE + SLE + WiFi 三射频融合**
- **BLE 5.0** 作为手机入口（GATT Write/Notify），nRF Connect / LightBlue 即可使用
- **SLE 2M PHY** 作为 Mesh 骨干网，节点间最大 5 并发连接（1 Server + 4 Client）
- **WiFi SoftAP** 热点 + TCP Socket (8080 端口)，PC 端高速注入图片数据
- 广播名 `sle_mesh_XXXX` 自动地址解析，兼容自动/手动寻址
- BLE + WiFi 互斥保护，同一时刻仅一个上行通道活跃
- **CLIENT_ONLY 模式**：网关节点可禁用 Server 角色，仅作为 Client 连接子节点

</td>
</tr>
<tr>
<td width="50%">

**🖼️ 可靠图片传输引擎**
- **FAST 模式**：窗口化批量发送（AIMD 拥塞控制 + 慢启动，窗口最大 80）
- **ACK 模式**：逐包确认，适用于高丢包弱信号环境
- **组播 v3**：一次广播最多 **16** 节点同步接收，独立位图补包
- **邻居拉取补包 (v4)**：接收端可向邻居节点请求缺失包，减少回源重传
- CHECKPOINT 分段检查点 + 位图精确重传（覆盖 200 包）
- **跳数自适应**：1/2/3/5-hop 分别使用差异化流控参数
- ACK 代理 v2.2：网关本地缓存 → 手机先回 ACK → FC 引擎异步注入 Mesh
- 96KB 接收缓冲区，最多 200 包 @480B 载荷，支持大图传输

</td>
<td width="50%">

**🎨 多格式图像处理管线**
- **RAW 1bpp**：黑白二值直驱墨水屏，零解码开销
- **RLE 压缩**：自研变长游程编码，压缩率 50–80%，流式逐包解码
- **JPEG 六色抖动**：TJpgDec 逐 MCU 行解码 + Floyd-Steinberg 误差扩散
- 7.3 寸六色 ePaper (800×480) 驱动，支持黑/白/黄/红/蓝/绿
- 流式解码 + SPI 直出，**52KB 工作内存零堆分配**
- WiFi 通道支持本地显示 + Mesh 转发两种目标模式

</td>
</tr>
<tr>
<td width="50%">

**💪 健壮性与自愈设计**
- **11 项生产环境补丁** (P1–P22c) + **多项性能优化** (O1–O13)
- **Turbo 模式**：传输期间动态压缩 SLE 连接间隔 (50ms → 10ms)
- **P8 conn_id 冲突防护**：退避+冷却+上限三重策略（4 次失败后 30min 冷却）
- **P22 网络分裂自愈**：双向连接消除 + 孤立节点槽位释放 + 环路检测
- **P3 Fallback 组网**：孤立节点放宽地址限制加速入网
- **P10 Server 单向检测**：20s 无数据自动释放连接
- F19 Turbo 帧乱序防护 + F30 帧级旧消息过滤
- **网络稳定性检测**：FC 启动前自动预检（5s 窗口内 <3 路由失效才允许传输）

</td>
<td width="50%">

**📊 全网拓扑可视化**
- 手机/PC 一键发起拓扑查询 (0xFE 0x01)
- 广播请求 + 各节点单播回复邻居列表
- 网关在 10s 收集窗口内汇总响应，最多 64 节点（O11 自动重试）
- 完整拓扑数据通过 BLE Notify / WiFi Socket 返回上位机
- 配套 **[MeshGateway App](https://github.com/time2024/MeshGatewayAPP)**：
  - 网关/节点网格卡片 + 跳数距离标签
  - 交互式图片裁剪 + 六色抖动预览
  - 长按多选组播 + 实时进度条
  - 30s 自动刷新拓扑 + 通信日志

</td>
</tr>
</table>

---

## 🏆 核心创新点

> 以下创新点均为本项目自主设计实现，非移植或简单调用第三方库。

### 创新一：首个星闪 SLE Mesh 自组网协议栈

**问题**：华为星闪 (NearLink/SparkLink) 是新一代近距离无线通信技术，但官方仅提供点对点 SLE UART 示例，业界无任何开源 Mesh 组网实现。

**方案**：从零自主设计并实现了完整的**四层 Mesh 协议栈**：

| 层次 | 实现模块 | 核心能力 |
|------|---------|---------|
| **传输层** | `mesh_transport.c` | 连接池管理 (5×)、Server/Client 双角色、CRC16-CCITT 校验、Turbo 动态连接间隔 |
| **路由层** | `mesh_route.c` | 主动式距离向量 (DV) 路由、HELLO-DV 2-hop 学习、毒性逆转防环、路由超时自动清理 |
| **协议层** | `mesh_forward.c` | 单播/广播/组播三种转发模式、256 条帧去重缓存、广播限速防风暴 |
| **应用层** | `ble_gateway.c` / `image_receiver.c` | AIMD 图传流控引擎、CHECKPOINT 机制、组播 v3、拓扑收集 |

**创新性**：填补了星闪生态 Mesh 自组网的空白，是目前唯一开源的 SLE Mesh 协议栈实现。

### 创新二：AIMD 拥塞控制 + 跳数自适应流控

**问题**：SLE 无线链路带宽有限且不稳定，多跳传输丢包率随跳数显著增加，固定参数无法兼顾吞吐量与可靠性。

**方案**：借鉴 TCP 拥塞控制思想，设计了 **AIMD (Additive Increase / Multiplicative Decrease)** 窗口流控算法，并创新性地引入**慢启动阈值 (ssthresh)** 和**跳数自适应参数**：

```
每个 CHECKPOINT 周期:
  无丢包 → W = min(W + W/4, 80)    // 加性增长
  有丢包 → W = max(W / 2, 8)       // 乘性衰减 + 位图精确补包
慢启动: W < ssthresh 时指数增长，超过后线性增长
```

| 跳数 | 初始窗口 | 包间延迟 | RTO | ssthresh |
|:----:|:-------:|:-------:|:----:|:-------:|
| 1-hop | 20 | 5ms | 600ms | 50 |
| 2-hop | 15 | 7ms | 1200ms | 30 |
| 3-hop | 12 | 10ms | 2000ms | 30 |
| 5+-hop | 8 | 15ms | 3500ms | 20 |

**创新性**：将经典互联网拥塞控制理论首次应用于星闪 Mesh 无线图传场景，结合跳数维度的自适应参数调整，在吞吐量和可靠性之间取得最优平衡。

### 创新三：三级图像编码 + 流式零堆解码管线

**问题**：嵌入式设备堆内存极为有限（~143KB），传统图像处理需要大量中间缓冲区，无法同时容纳 Mesh 协议栈和图像解码。

**方案**：设计了三级图像编码体系 + 流式解码管线：

```
┌─────────────────────────────────────────────────────────────┐
│  编码格式        压缩率      解码复杂度    适用场景          │
├─────────────────────────────────────────────────────────────┤
│  RAW 1bpp       无压缩       O(1)         低延迟黑白图      │
│  RLE 变长游程    50-80%      O(n) 流式     黑白图高压缩      │
│  JPEG+抖动      90%+        O(n) 流式     六色彩色图        │
└─────────────────────────────────────────────────────────────┘
```

- **RLE 编码**：自研变长游程编码格式（Literal 7-bit + RLE Varint），流式解码器 (`rle_ctx_t`) 支持逐包喂入、跨包续接
- **JPEG 六色抖动**：TJpgDec 逐 MCU 行解码 → Floyd-Steinberg 误差扩散 → 6 色量化 → SPI 直出 ePaper，工作内存仅 52KB 且零堆分配

**创新性**：在极端资源受限（~143KB 堆）的嵌入式平台上实现了完整的多格式图像处理管线，流式设计避免了传统方案所需的 192KB+ 中间缓冲区。

### 创新四：网络自愈与故障快速收敛机制

**问题**：真实无线环境中，节点掉电、信号遮挡、SLE 协议栈 conn_id 冲突等问题频发，网络极易分裂且难以自动恢复。

**方案**：设计了多层次网络自愈机制：

| 机制 | 检测方式 | 恢复策略 |
|------|---------|---------|
| **三维僵尸检测** (P6+P7) | RX 超时 30s / 连续发送失败 ≥10 次 / 单向通信检测 | 自动断开释放连接槽位 |
| **conn_id 冲突防护** (P8) | 冲突计数 + 退避乘数 ×4 | 连续冲突 4 次放弃 + 30 分钟冷却重试 |
| **网络分裂自愈** (P22) | 双向连接检测 / 孤立节点 60s / 环路检测 | 消除冗余连接释放 Server 槽位 |
| **Fallback 组网** (P3) | 邻居不足 <2 持续 30s | 放宽地址大小限制允许反向连接 |
| **分区桥接** (P22+P3) | 邻居 <3 持续 2 分钟 | 主动尝试跨分区建立桥接连接 |

**创新性**：通过 23 项生产环境实测补丁，系统性解决了星闪 SLE 协议栈底层 Bug 导致的网络稳定性问题，实现了"自发现、自组网、自愈合"的完全自治网络。

### 创新五：BLE + SLE + WiFi 三射频融合网关

**问题**：单一无线入口受限于协议特性，无法同时满足手机便捷操控和 PC 高速传输的需求。

**方案**：在同一节点上实现三种无线协议的融合共存：

```
📱 手机 ──BLE GATT──┐
                      ├──► 网关节点 (H3863) ──SLE Mesh──► 多跳中继 ──► 墨水屏
💻 PC ──WiFi Socket──┘         ↑
                          WiFi SoftAP (192.168.43.1:8080)
                          自动设备发现 (探测魔数 0xFE)
                          BLE/WiFi 互斥保护
```

**创新性**：在单芯片上实现 BLE 5.0 + SLE 2M + WiFi SoftAP 三射频共存，手机通过 BLE 便携操控，PC 通过 WiFi 高速批量传输，两种入口共享 Mesh 网络和流控引擎。

### 创新六：树形拓扑自构建与层级级联激活

**问题**：Mesh 网络中多节点同时连接导致拓扑混乱，网关无法有效控制拓扑结构，广播风暴和网络环路难以避免。

**方案**：设计了 **GW_CLAIM 协议 (0xFC)** + **层级级联激活**机制：

```
网关手机连接后:
  1. 广播 GW_CLAIM 声明自身为网关 (0xFC)
  2. 网关 SERVER 槽位 2s 后释放（CLIENT_ONLY 模式）
  3. 子节点收到 GW_CLAIM 后锁定拓扑 (7s)
  4. 层级级联激活: L1=15s, L2=30s, L3=45s ...
     → 各层节点按延迟依次开启 Client 连接
  5. 最终形成以网关为根的树形拓扑
```

**创新性**：在分布式自组网的基础上，通过层级级联激活和网关声明协议，实现了确定性的树形拓扑构建，避免了传统 Mesh 网络中广播风暴和环路问题。

---

## 🏗️ 系统架构

```
┌──────────────────────────────────────────────────────────────────────────────┐
│                 📱 MeshGateway Android App (Kotlin/Compose)                   │
│  BleManager (BLE+状态机) → MeshProtocol (协议编解码) → ImageRleEncoder (RLE) │
│  MainActivity (Compose UI: 扫描/拓扑/裁剪/预览/组播/日志)                     │
│  图片管线: ImagePicker → CropDialog → 6色抖动/JPEG/RLE → 分包发送            │
│  详见: https://github.com/time2024/MeshGatewayAPP                            │
└──────────────────────────┬───────────────────────────────────────────────────┘
                            │ BLE GATT (Write / Notify, MTU=247)
                            ▼
┌──────────────────────────────────────────────────────────────────────────────┐
│                  💻 PC 端 (Python / 自定义工具)                               │
│            WiFi SoftAP 连接 → TCP Socket (192.168.43.1:8080)                 │
│            探测魔数 0xFE 自动发现 → 14B Header + Data 传输协议                │
└──────────────────────────┬───────────────────────────────────────────────────┘
                            │ WiFi TCP Socket
                            ▼
┌──────────────────────────────────────────────────────────────────────────────┐
│                   Gateway Node (BearPi-Pico H3863)                           │
│  ┌────────────────────────────────────────────────────────────────────────┐  │
│  │  📱 BLE Layer: ble_gateway.{h,c}                                      │  │
│  │  BLE GATT Server · 手机命令协议解析 (0x01~0x0A / 0x81~0x8A)           │  │
│  │  ACK 代理 v2.2 · 拓扑收集 · BLE/WiFi 互斥                             │  │
│  ├────────────────────────────────────────────────────────────────────────┤  │
│  │  🌐 WiFi Layer: wifi_softap.{h,c} + wifi_socket_server.{h,c}         │  │
│  │  SoftAP 热点 (ch6, 192.168.43.1) · TCP 8080 · 14B 协议头             │  │
│  │  探测/发现 · TOPO 命令 · 本地显示/Mesh转发 双模式                       │  │
│  ├────────────────────────────────────────────────────────────────────────┤  │
│  │  🖼️ FC Engine: AIMD 流控引擎                                          │  │
│  │  FAST/ACK/MCAST 三模式 · 窗口控制 (W=8~80) · CHECKPOINT 机制          │  │
│  │  跳数自适应参数 · 慢启动 (ssthresh) · 位图精确补包 · Turbo         │  │
│  ├────────────────────────────────────────────────────────────────────────┤  │
│  │  📦 Mesh Protocol: mesh_forward.{h,c}                                 │  │
│  │  消息类型分发 · Unicast/Broadcast/Multicast · 256 条帧去重缓存         │  │
│  │  广播限速 (20帧/s@1000ms) · MCAST 目标管理                            │  │
│  ├────────────────────────────────────────────────────────────────────────┤  │
│  │  🗺️ Mesh Route: mesh_route.{h,c} (DV)                               │  │
│  │  128 条路由表 · HELLO-DV 2-hop 路由学习 · 毒性逆转防环               │  │
│  │  DV 摘要广播 · 链路断裂快速收敛 · 路由超时自动清理                    │  │
│  ├────────────────────────────────────────────────────────────────────────┤  │
│  │  🔗 Mesh Transport: mesh_transport.{h,c}                              │  │
│  │  连接池 (5×) · Server/Client 双角色 · CRC16 校验 · Turbo 模式         │  │
│  │  P6+P7 僵尸检测 · P8 conn_id 冲突防护 · P22 分裂自愈                  │  │
│  │  P3 Fallback 组网 · P10 Notify 延迟 · P11 Exchange 重试               │  │
│  └────────────────────────────────────────────────────────────────────────┘  │
└──────────────────────────┬───────────────────────────────────────────────────┘
                            │ SLE (SparkLink) 2M PHY
              ┌─────────────┴─────────────┐
              ▼                           ▼
┌───────────────────────┐       ┌───────────────────────────────────────────┐
│    Relay Node(s)      │       │         Receiver Node                     │
│   (纯中继转发)         │──SLE──│  🖼️ image_receiver.c                     │
│   DV 路由中继         │       │     位图跟踪 · 5轮补包 · CRC16 校验      │
│   Turbo 动态间隔      │       │  📐 image_rle.c                          │
│   僵尸检测 + 自愈     │       │     流式 RLE 解码 · 跨包续接              │
│                       │       │  📷 jpeg_decoder.c + tjpgd.c             │
│                       │       │     JPEG MCU行解码 · Floyd-Steinberg 抖动 │
│                       │       │  🖥️ epaper.c + epaper_init.c              │
│                       │       │     7.3" 800×480 6色 · SPI 驱动           │
└───────────────────────┘       └───────────────────────────────────────────┘
```

### 协议栈层次

```
┌─────────┬────────────────────────────────────────────────────────────────────┐
│ 应用层  │ BLE 命令协议 (0x01~0x0A) │ WiFi Socket 协议 │ 拓扑查询 (0xFE)    │
│         │ 图片流控 FC (FAST/ACK/MCAST) │ 组播目标管理 │ ACK 代理            │
├─────────┼────────────────────────────────────────────────────────────────────┤
│ 协议层  │ 消息类型分发 │ 单播/广播/组播 │ 256 条去重 │ 广播限速 20帧/s     │
│         │ TTL 衰减 │ CRC16 校验 │ 帧头 16B + Payload 504B                │
├─────────┼────────────────────────────────────────────────────────────────────┤
│ 路由层  │ DV 主动式路由: HELLO-DV 广播 │ 128 条路由表 │ 毒性逆转防环       │
│         │ 2-hop 路由学习 │ 路由超时 (4×HELLO)  │ 链路断裂快速收敛          │
├─────────┼────────────────────────────────────────────────────────────────────┤
│ 传输层  │ 连接池 (5×) │ Server/Client 双角色 │ Turbo 10ms │ 僵尸检测       │
│         │ conn_id 冲突防护 │ 网络分裂自愈 │ Fallback 组网                   │
├─────────┼────────────────────────────────────────────────────────────────────┤
│ 物理层  │ SLE (SparkLink 2M PHY) ←→ SLE │ BLE 5.0 ←→ Phone                │
│         │ WiFi SoftAP (802.11n) ←→ PC   │ SPI ←→ ePaper                    │
└─────────┴────────────────────────────────────────────────────────────────────┘
```

### 图像处理管线

```
              手机/PC 端                         设备端 (Receiver)
┌──────────────────────────┐        ┌──────────────────────────────────────┐
│  模式 0: RAW 1bpp        │───────►│ 直接写入 ePaper (黑白二值)            │
│  无压缩, 10.8KB/240×360  │        │ EPD_display_1bpp()                   │
├──────────────────────────┤        ├──────────────────────────────────────┤
│  模式 1: RLE 压缩 1bpp   │───────►│ rle_decode() 流式解压                │
│  2-5KB, 压缩率 50-80%    │        │ → EPD_display_1bpp()                 │
├──────────────────────────┤        ├──────────────────────────────────────┤
│  模式 2: JPEG 六色       │───────►│ jpeg_decode_stream_epd()             │
│  5-90KB, 高质量彩色图    │        │ TJpgDec MCU行解码 → F-S 6色抖动      │
│                          │        │ → EPD_SendData() SPI 直出 (零缓冲)   │
└──────────────────────────┘        └──────────────────────────────────────┘
```

---

## 🚀 快速开始

### 硬件准备

| 数量 | 硬件 | 角色 | 说明 |
|:---:|------|------|------|
| 1块 | BearPi-Pico H3863 | **Gateway** | BLE + WiFi + SLE 三射频网关，连接手机/PC 和 Mesh 网络 |
| 0~N 块 | BearPi-Pico H3863 | **Relay** | 纯中继转发，自动参与 DV 路由，扩展网络覆盖范围 |
| 1~M 块 | BearPi-Pico H3863 + 7.3" ePaper | **Receiver** | 接收图片 + 墨水屏显示（支持 1bpp/RLE/JPEG 三种编码） |

> **最小配置**：2 块板（1 Gateway + 1 Receiver）即可体验端到端图传  
> **推荐配置**：3~4 块板体验多跳 Mesh 的路由自发现能力  
> **组播演示**：6+ 块板可体验一键组播同步到多块屏幕  
> **压力测试**：理论支持 32+ 节点（路由表 128 条，地址空间 65,533）

### 环境搭建

**1. 获取 SDK**
```bash
git clone https://gitee.com/bearpi/bearpi-pico_h3863.git
cd bearpi-pico_h3863
```

**2. 复制本项目**
```bash
# 克隆本项目
git clone https://github.com/time2024/sle-mesh-networking.git

# 复制到 SDK samples 目录
cp -r sle-mesh-networking/ application/samples/products/sle_mesh_networking/
```

**3. 启用编译选项**

编辑 `build/config/target_config/ws63/config.cmake`（或通过 menuconfig），启用：
```cmake
set(SAMPLE_SUPPORT_SLE_MESH ON)
```

**4. 配置节点地址**（可选）

默认使用 **EFUSE Die-ID 自动地址**（从芯片出厂唯一标识折叠推导 16-bit 地址），无需修改即可组网。如需手动指定：
```c
// mesh/common/mesh_config.h
#define MESH_NODE_ADDR  0x0001   // 每块板设不同值：0x0001 ~ 0xFFFD
```

**5. 编译**
```bash
python build.py ws63-liteos-app
```

**6. 烧录**

使用 HiBurn 工具烧录 `output/ws63/` 下生成的固件到每块开发板。

> 💡 **提示**：所有板子烧录**同一份固件**，节点角色（Gateway/Relay/Receiver）由运行时自动协商——连接了 ePaper 的节点自动成为 Receiver，连接了手机/PC 的节点自动成为 Gateway，其余为 Relay。

**7. 上电组网**

所有板子上电后将**自动扫描、建连、组网**。通过串口（115200 baud）可看到：
```
[sle mesh] transport init ok
[sle mesh] my addr: 0xEBD8 (auto, from EFUSE)
[sle mesh] server connected: conn_id=0, total=1
[sle mesh] neighbor addr update: conn_id=0, 0x0000 -> 0xB3F1
[sle mesh] HELLO sent, neighbors=1
[sle mesh] route add: dest=0x7A2C via 0xB3F1, hops=2
```

**8. 连接与使用**

**方式 A — 手机 BLE 连接（推荐）：**
使用配套 **[MeshGateway Android App](https://github.com/time2024/MeshGatewayAPP)**（Kotlin + Jetpack Compose），功能包括：
- 自动扫描 `SLE_GW_XXXX` 网关 → 一键连接
- 拓扑可视化（网关 + 节点网格，跳数显示）
- 交互式图片裁剪（四角缩放、拖动平移、旋转、三分线辅助）
- 三种编码预览（4bpp 六色抖动 / RLE 压缩 / JPEG 自适应）
- FAST / ACK 双传输模式 + 组播同步（长按多选节点）
- 实时传输进度 + 通信日志

也可使用 nRF Connect / LightBlue 连接名为 `SLE_GW_XXXX` 的设备手动发送。

**方式 B — PC WiFi 连接：**
1. PC 连接 WiFi 热点 `sle_gw_XXXX`（密码 `12345678`）
2. 向 `192.168.43.1:8080` 建立 TCP 连接
3. 发送探测魔数 `0xFE` 可获取网关名称
4. 按 14B 协议头 + 图片数据格式发送即可

---

## ⚙️ 配置指南

所有参数集中在 [`mesh/common/mesh_config.h`](sle_mesh_networking/mesh/common/mesh_config.h)，带有详细注释和调优建议（92 个可调参数）。

### 网络基础参数

| 参数 | 默认值 | 说明 | 调优方向 |
|------|:------:|------|----------|
| `MESH_NODE_ADDR` | `0` (自动) | 节点 16-bit 地址，自动模式从 EFUSE Die-ID 推导 | 手动模式设 0x0001~0xFFFD |
| `MESH_MAX_SERVER_CONN` | `1` | Server 入向连接数 | ⚠️ 芯片硬限制，勿改 |
| `MESH_MAX_CLIENT_CONN` | `4` | Client 出向连接数 | ⚠️ 芯片硬限制，勿改 |
| `MESH_DEFAULT_TTL` | `15` | 帧生存跳数 | 网络直径 > 15 时增大 |
| `MESH_MCAST_MAX_TARGETS` | `16` | 单次组播最大目标数 | 受 Mesh 帧空间限制 |
| `MESH_CONNECT_FILTER_ADDR` | `0x0000` | 连接白名单（调试用） | 生产环境保持 0x0000 |
| `MESH_DEDUP_CACHE_SIZE` | `256` | 帧去重缓存条目数 | 大网络需更大缓存 |
| `MESH_ROUTE_TABLE_SIZE` | `128` | 路由表最大条目数 | ≥ 网络节点总数 |

### 定时器参数

| 参数 | 默认值 | 说明 | 约束关系 |
|------|:------:|------|----------|
| `MESH_HELLO_INTERVAL_MS` | `5000ms` | HELLO 心跳间隔 | ≥ 3000ms |
| `MESH_SCAN_INTERVAL_MS` | `5000ms` | 邻居扫描周期 | 建议 ≈ HELLO_INTERVAL |
| `MESH_ROUTE_TIMEOUT_MS` | `90000ms` | 路由条目超时 | **必须 > HELLO × 3** |
| `MESH_ZOMBIE_TIMEOUT_MS` | `30000ms` | 僵尸连接超时 | **必须 > HELLO × 3** |
| `MESH_SEND_FAIL_THRESHOLD` | `10` | 快速僵尸判定阈值 | 5 ~ 20 |
| `MESH_FC_TICK_MS` | `5ms` | FC 活跃时主循环间隔 | 3 ~ 50ms |
| `MESH_MAIN_LOOP_INTERVAL_MS` | `100ms` | 空闲时主循环间隔 | 50 ~ 500ms |

### DV 路由协议参数

| 参数 | 默认值 | 说明 | 调优建议 |
|------|:------:|------|----------|
| `MESH_DV_ROUTE_EXPIRE_MULT` | `4` | 路由超时倍数 (4×HELLO = 20s) | 3 ~ 6，大网络可增大 |
| `MESH_HELLO_INTERVAL_MS` | `5000ms` | HELLO-DV 广播间隔 | 3000 ~ 30000ms |
| `MESH_ROUTE_TABLE_SIZE` | `128` | 路由表最大条目数 | ≥ 网络节点总数 |

### 跳数自适应流控参数

| 跳数 | 初始窗口 (W) | 包间延迟 (D) | RTO 下限 | ssthresh |
|:----:|:-----------:|:-----------:|:---------:|:--------:|
| 1-hop | 20 | 5ms | 600ms | 50 |
| 2-hop | 15 | 7ms | 1200ms | 30 |
| 3-hop | 12 | 10ms | 2000ms | 30 |
| 5+-hop | 8 | 15ms | 3500ms | 20 |
| 组播 | W=20 | - | 5000ms | - |

### SLE 射频参数

| 参数 | 默认值 | 说明 |
|------|:------:|------|
| `MESH_SLE_MTU_SIZE` | `520B` | MTU 大小，双端需一致 |
| `MESH_SLE_CONN_INTV_MIN/MAX` | `0x64` (50ms) | 常规连接间隔 |
| `MESH_SLE_TURBO_INTV` | `0x14` (10ms) | Turbo 模式连接间隔 |
| `MESH_SLE_ADV_INTV` | `0xC8` (100ms) | 广播间隔 |
| `IMG_FC_PKT_PAYLOAD` | `480B` | 单包有效载荷 |

### 网络自愈参数

| 参数 | 默认值 | 说明 |
|------|:------:|------|
| `MESH_P3_FALLBACK_TIMEOUT_MS` | `30s` | 邻居不足时放宽连接限制 |
| `MESH_PARTITION_HEAL_TIMEOUT_MS` | `120s` | 分区自愈检测周期 |
| `MESH_CONFLICT_COOLDOWN_MS` | `30min` | conn_id 冲突退避冷却 |
| `MESH_P22C_HEAL_INTERVAL_MS` | `30s` | 分裂自愈检查周期 |
| `MESH_P22C_ISOLATION_THRESHOLD_MS` | `60s` | 孤立节点判定阈值 |

### 推荐配置方案

| 场景 | HELLO | DV 超时倍数 | 路由超时 | Turbo | 说明 |
|------|:-----:|:--------:|:-------:|:-----:|------|
| **小网络** (≤8 节点) | 3s | 4× (12s) | 60s | ✅ | 快速收敛，低延迟 |
| **大网络** (32 节点) | 10s | 4× (40s) | 150s | ✅ | 减少广播风暴 |
| **低功耗** | 30s | 6× (180s) | 180s | ❌ | 最小化射频活动 |
| **图传优先** | 5s | 4× (20s) | 90s | ✅ | 默认配置，平衡性能 |

---

## 📚 技术文档

### 帧格式

所有 Mesh 帧共用 16 字节帧头（`mesh_header_t`，`__attribute__((packed))`，小端字节序），之后紧跟 0~504 字节有效载荷：

```
 Byte:  0      1      2       3     4-5    6-7    8-9   10-11  12-13  14-15
       ┌──────┬──────┬───────┬─────┬─────┬─────┬─────┬──────┬──────┬──────┐
       │magic │ ver  │ type  │ ttl │ src │ dst │ seq │ len  │ hop  │ CRC  │
       │ 0xAE │ 0x01 │(1byte)│     │ (2B)│ (2B)│ (2B)│ (2B) │ (2B) │(2B) │
       └──────┴──────┴───────┴─────┴─────┴─────┴─────┴──────┴──────┴──────┘
       │                  payload (0 ~ 504 bytes)                           │
       └────────────────────────────────────────────────────────────────────┘

  magic:     帧起始标识 0xAE，接收端首先校验此值过滤非 mesh 帧
  version:   协议版本号 0x01
  msg_type:  消息类型 (见下表)
  ttl:       生存时间，每跳减 1，为 0 时丢弃（默认 10）
  src_addr:  源节点 16-bit Mesh 地址
  dst_addr:  目标地址，0xFFFF = 广播
  seq_num:   源节点自增序列号，用于帧去重
  payload_len: 有效载荷长度
  hop_count: 已跳转次数
  checksum:  CRC16-CCITT 校验（校验范围：magic → payload 末尾，不含 checksum 自身）
```

### 消息类型一览

**Mesh 核心消息 (mesh_msg_type_t)**

| Type | 名称 | 方向 | 说明 |
|:----:|------|------|------|
| `0x01` | UNICAST | 单播 | 应用层有效载荷，逐跳路由转发 |
| `0x02` | BROADCAST | 广播 | 全网洪泛，256 条去重缓存防环路 |
| `0x20` | HELLO-DV | 广播 | 心跳 + DV 路由摘要（邻居列表 + 距离向量，毒性逆转） |

**图传协议命令字 (image_receiver.h)**

| Cmd | 名称 | 方向 | 说明 |
|:---:|------|------|------|
| `0x04` | IMG_START | GW→RX | 图传开始：含宽/高/模式(RAW/RLE/JPEG)/传输模式(FAST/ACK) |
| `0x05` | IMG_DATA | GW→RX | 数据分包：`[cmd, seq_hi, seq_lo, len_hi, len_lo, payload(480B)]` |
| `0x06` | IMG_END | GW→RX | 传输结束：含 CRC16 校验值 |
| `0x07` | IMG_CANCEL | GW→RX | 源端主动取消传输 |
| `0x08` | CHECKPOINT | GW→RX | 分段检查点：网关分段发完后查询进度 |
| `0x0A` | MCAST_START | GW→ALL | 组播开始：含目标地址列表 + 图片元信息 |
| `0x0B` | PULL_REQ | RX→邻居 | 邻居拉取补包请求 (v4)：接收端向邻居节点请求缺失包 |
| `0x0C` | PULL_RESP | 邻居→RX | 邻居拉取补包响应 (v4)：邻居节点转发缺失包 |
| `0x85` | IMG_ACK | RX→GW | 逐包确认（ACK 模式） |
| `0x86` | IMG_RESULT | RX→GW | 最终结果：OK / OOM / TIMEOUT / CRC_ERR |
| `0x87` | IMG_MISSING | RX→GW | 缺包位图：`[cmd, cnt_hi, cnt_lo, bitmap[30]]` |
| `0x88` | CHKPT_ACK | RX→GW | 检查点应答：已收包数 + 状态 |

**控制帧**

| Prefix | 名称 | 方向 | 说明 |
|:------:|------|------|------|
| `0xFD` | TURBO | GW→中继 | Turbo 控制：`[0xFD, ON/OFF, seq_hi, seq_lo]`，F19 乱序防护 |
| `0xFE 0x01` | TOPO_REQ | 广播 | 拓扑查询请求 |
| `0xFE 0x02` | TOPO_RESP | 单播 | 拓扑响应：各节点回复邻居列表到网关 |

### WiFi Socket 协议

```
PC → 设备 (TCP 8080):
  [Header 14B]  magic(0xAA55, 2B) + width(2B) + height(2B) + mode(1B)
                + dst_hi(1B) + dst_lo(1B) + reserved(1B) + data_size(4B)
  [Data N bytes] 图片数据 (JPEG 或 1bpp)

  dst_addr = 0xFFFF: 本地 ePaper 显示
  dst_addr = 其他:   通过 Mesh 转发到指定节点

设备 → PC (1 byte):
  0x00=OK, 0x01=OOM, 0x02=decode_fail, 0x03=BUSY

探测协议: 发送 0xFE → 服务器回复网关名称字符串
命令协议: 0xFD + 0x03 → TOPO 查询
```

### DV 路由学习机制

```
主动式距离向量 (Distance Vector) 路由 —— 完全通过 HELLO-DV 被动学习，无 RREQ/RREP/RERR:

1. 每个节点每隔 HELLO_INTERVAL (5s) 广播 HELLO-DV 消息
2. HELLO-DV 携带 DV 摘要: [目标地址, 跳数] × N 条
3. 接收方通过 DV 摘要学习/更新路由表:
     • 新目标 → 添加路由 (dest, next_hop=sender, hops=dv_hops+1)
     • 更短路径 → 更新路由
     • 同下一跳更长 → 更新（链路变差）
4. 毒性逆转 (Poison Reverse): 向目标邻居发送 DV 时，
   将从该邻居学来的路由设置 hop=0xFF (无穷大)，防止计数无穷大
5. 路由超时: 4×HELLO_INTERVAL (20s) 未刷新则自动删除
6. 链路断裂: 邻居断开时立即清除经过该邻居的所有路由

  A ──HELLO(DV: [D/1])──► B    B 学到: dest=D, via=A, hops=2
  A ◄──HELLO(DV: [C/1])── B    A 学到: dest=C, via=B, hops=2
  → 无需 RREQ 洪泛，2-hop 路由自动建立
  → 更深路由通过多轮 HELLO 递进学习

优势: 无路由发现延迟、实现简洁、占用内存少、收敛快
适用: 中小规模网络 (≤128 节点)，拓扑变化频率中等
```

### 图片传输流程（FAST + 组播）

```
  Phone/PC      Gateway              Relay              Receiver(s)
    │  Write/TCP   │                   │                   │
    │ ──────────► │   FC_START_WAIT   │                   │
    │  ACK(BLE)   │  (跳数自适应延迟)  │                   │
    │ ◄────────── │                   │                   │
    │             │  MCAST_START ───► │ ─────────────────► │×N (最多16)
    │             │  TURBO ON    ───► │ (10ms interval)   │
    │             │                   │                   │
    │             │  ┌─ 批量发送 Window 个包 ─────────────┐│
    │             │  │  DATA(seq=0) ──►│──────────────────►││
    │             │  │  DATA(seq=1) ──►│──────────────────►││
    │             │  │  ...           │                   ││
    │             │  └────────────────────────────────────┘│
    │             │  CHECKPOINT ────► │──────────────────► │
    │             │                   │ CHKPT_ACK(bitmap)◄──│ (×N 独立回复)
    │             │ ◄─────────────── │ [AIMD 窗口调整]    │
    │             │                   │                   │
    │             │ (若有丢包: FC_RETRANSMIT 位图精确补包)  │
    │             │                   │                   │
    │             │  IMG_END ───────► │──────────────────► │
    │             │                   │  RESULT(status) ◄── │ (×N)
    │  Notify/TCP │                   │                   │
    │ ◄────────── │  TURBO OFF  ────► │ (50ms interval)   │
    │             │                   │          📺 刷新屏幕！
```

### AIMD 流控算法

```
初始:  W=20, D=5ms (1-hop 为例), ssthresh=50

每个 CHECKPOINT 周期:
  if (全部收到, 无丢包):
    if W < ssthresh: W = W × 2    // 慢启动——指数增长
    else: W = W + W/4              // 拥塞避免——加性增长
    W = min(W, W_MAX)
    D = max(D - 1, D_MIN)          // 减少包间延迟
  else (有丢包, 位图补包):
    ssthresh = W / 2                // 记录拥塞点
    W = max(W / 2, W_MIN)          // Multiplicative Decrease（乘性减）
    D = min(D + 2, D_MAX)          // 增加包间延迟

W_MAX=80, W_MIN=8, D_MIN=3ms, D_MAX=30ms

FC 状态机:
  FC_IDLE → FC_START_WAIT → FC_SENDING → FC_WAIT_CHKPT →
  FC_SEND_END → FC_WAIT_RESULT → FC_RETRANSMIT → [循环或完成]
```

### 位图补包机制

Receiver 通过 30 字节位图上报缺失包，精准触发选择性重传：

```
CHKPT_ACK/MISSING 报文: [cmd, cnt_hi, cnt_lo, status, bitmap[25]]

bitmap[0] bit0 = seq 0 缺失
bitmap[0] bit1 = seq 1 缺失
...
bitmap[24] bit7 = seq 199 缺失

Gateway 仅重传 bitmap 中标记的包（FC_RETRANSMIT 状态），不重传全部。
最大可追踪 200 个包的缺失状态（25×8 bits）。
补包最多 5 轮，超过则上报 CRC_ERR。
```

### 组播 v3 + 邻居拉取补包 (v4)

```
组播 v3 机制:
1. App/PC 发送 MCAST_START（含目标地址列表，最多 16 个）
2. Gateway 广播 MCAST_START 到 Mesh 全网
3. 目标节点接收并锁定 gateway 地址开始接收
4. Gateway 自身（若在目标列表中）自动标记 done
5. 数据包广播发送，所有目标节点同时接收
6. 每个 Receiver 独立回复 CHKPT_ACK / RESULT
7. Gateway 等待所有目标 RESULT，或超时后重试（最多 3 轮）
8. 全部完成后通过 BLE Notify / WiFi Socket 向上位机上报结果

邻居拉取补包 v4 (PULL_REQ/PULL_RESP):
- 接收端发现缺包后，优先向邻居节点发送 PULL_REQ (0x0B)
- 邻居若已缓存该包，直接通过 PULL_RESP (0x0C) 转发
- 减少回源重传的跳数和延迟，提高多跳场景补包效率
```

### RLE 编码格式

```
针对 1bpp 墨水屏图像设计的变长游程编码:

1) Literal (连续相同像素 < 8 个):
   |0|x|x|x|x|x|x|x|
   bit7 = 0, bit6~0 = 接下来的 7 个像素值

2) RLE (连续相同像素 >= 8 个):
   |1|val|has_next|count_low5|  [续传字节...]
   bit7 = 1 (RLE 标记)
   bit6 = 像素值 (0=黑, 1=白)
   bit5 = 是否有后续字节继续编码长度
   bit4~0 = (实际长度 - 8) 的低 5 位
   后续字节: 类 Protobuf Varint, 每字节 7 位有效数据, 最高位为续传标记

解码器: rle_ctx_t 流式状态机, 支持逐包喂入 + 跨包续接
       OPCODE → READ_COUNT → EMIT 三状态循环
```

### JPEG 六色抖动解码

```
工作流程 (jpeg_decode_stream_epd):
  1. TJpgDec 逐 MCU 行 (16px) 解码 JPEG → RGB888
  2. Floyd-Steinberg 误差扩散抖动 → 6 色量化
     (黑/白/黄/红/蓝/绿，对应 ePaper 硬件色域)
  3. 4bpp 打包 → EPD_SendData() 逐行 SPI 直出
  4. 无需 192KB 中间帧缓冲区！

工作内存 (~52KB, 调用方提供 scratch, 零堆分配):
  TJpgDec 工作池:     4KB
  MCU 行条带 RGB:     width × 16 × 3 ≈ 38KB
  误差缓冲 (双行):    2 × width × 3 × 2 ≈ 10KB
```

---

## 📊 性能数据

> 数据来自实测，硬件：BearPi-Pico H3863，PHY：SLE 2M

### 图传性能

| 配置 | 图片格式 | 跳数 | 单节点传输 | 6节点组播 | 备注 |
|------|:-------:|:----:|:--------:|:-------:|------|
| FAST 1-hop | RAW 1bpp (10.8KB) | 1 | ~2~4 秒 | ~5~8 秒 | Turbo+AIMD 最优 |
| FAST 2-hop | RAW 1bpp (10.8KB) | 2 | ~6~10 秒 | ~15~20 秒 | 中继转发延迟增加 |
| FAST 3-hop | RAW 1bpp (10.8KB) | 3 | ~12~18 秒 | ~25~35 秒 | 保守参数保稳定 |
| ACK 模式 | RAW 1bpp (10.8KB) | 1 | ~8~15 秒 | N/A | 极可靠，弱信号环境 |
| FAST 1-hop | RLE (~3KB) | 1 | ~1~2 秒 | ~3~5 秒 | 压缩减少传输量 |
| FAST 1-hop | JPEG (~60KB) | 1 | ~8~15 秒 | ~20~30 秒 | 六色彩图 |

### 网络规模

| 指标 | 数值 | 说明 |
|------|:----:|------|
| **已测试规模** | 6 节点 | 1 跳/2 跳混合拓扑，稳定运行 |
| **地址空间** | 65,533 | 0x0001 ~ 0xFFFD |
| **单节点并发连接** | 5 | 1 Server + 4 Client（芯片硬限制）|
| **路由表容量** | 128 条 | `MESH_ROUTE_TABLE_SIZE` 可调 |
| **帧去重缓存** | 256 条 | 环形缓冲，自动淘汰旧条目 |
| **最大 TTL** | 15 跳 | 支持大网络直径 |
| **组播最大目标** | 16 节点 | 单次组播同步传输 |
| **图传缓冲区** | 96KB | 支持最大 200 包 @480B |

### 资源占用

| 资源 | 用量 | 说明 |
|------|:----:|------|
| **总堆内存** | ~143KB | LiteOS 系统堆 |
| **FC 缓冲** | 96KB (67%) | 图传接收缓冲区（BSS 段静态分配）|
| **Mesh 缓存** | ~10KB | 路由表 + 连接池 + 去重缓存 |
| **JPEG 解码** | 52KB | scratch 工作内存（零堆分配）|
| **任务栈** | 9KB | Mesh 主任务 (SLE_UART_TASK_STACK_SIZE=0x2400) |
| **堆余量** | ~19KB | WiFi + BLE 运行时动态分配 |

---

## 📂 项目结构

```
sle_mesh_networking/
├── mesh/                              # 🌐 Mesh 协议栈核心
│   ├── common/                        #   📋 公共定义
│   │   ├── mesh_config.h              #     ⚙️ 全部 92 个可调参数（含详细注释和调优建议）
│   │   ├── mesh_types.h              #     📐 帧头结构、消息类型、连接条目、状态机
│   │   └── mesh_api.h                #     🔌 应用层公共 API (send/broadcast/query)
│   ├── network/                       #   🔗 网络协议实现
│   │   ├── mesh_main.c               #     🚀 入口：任务调度 + 各模块初始化 + 主循环
│   │   ├── mesh_transport.{h,c}      #     🔗 传输层：连接池(5×) + 双角色 + 僵尸检测 + 自愈
│   │   ├── mesh_forward.{h,c}        #     📦 协议层：消息分发 + 去重(256) + 限速 + 组播
│   │   └── mesh_route.{h,c}          #     🗺️ 路由层：DV 主动式距离向量 + HELLO-DV + 2-hop + 毒性逆转
│   ├── gateway/                       #   🌉 BLE+WiFi 网关
│   │   └── ble_gateway.{h,c}         #     BLE GATT + AIMD 流控引擎 + 拓扑收集
│   └── image/                         #   🖼️ 图像处理管线
│       ├── image_receiver.{h,c}       #     图片接收状态机 + 位图跟踪 + 5轮补包
│       ├── image_rle.{h,c}            #     RLE 变长游程编码/解码（流式）
│       ├── jpeg_decoder.{h,c}         #     JPEG 流式解码 + F-S 六色抖动
│       ├── tjpgd.{h,c}               #     TJpgDec 精简 JPEG 解码库
│       └── tjpgdcnf.h                #     TJpgDec 配置
├── epaper/                            # 🖥️ 电子墨水屏驱动
│   ├── epaper.{h,c}                   #   7.3" 800×480 六色 ePaper (SPI)
│   └── epaper_init.c                  #   GPIO/SPI 引脚初始化
├── wifi/                              # 📶 WiFi SoftAP + Socket
│   ├── wifi_softap.{h,c}             #   SoftAP 热点启动 (192.168.43.1)
│   └── wifi_socket_server.{h,c}      #   TCP 8080 图片接收服务器
├── sle_uart_server/                   # 📥 SLE Server 角色
│   ├── sle_uart_server.{h,c}         #   SSAP Server + Notify 发送
│   └── sle_uart_server_adv.{h,c}     #   SLE 广播 + EFUSE Die-ID 地址生成
├── sle_uart_client/                   # 📤 SLE Client 角色
│   └── sle_uart_client.{h,c}         #   扫描连接 + Write 发送 + P11 重试
├── 📱 MeshGateway App (独立仓库)       # https://github.com/time2024/MeshGatewayAPP
│   ├── BleManager.kt                 #   BLE 引擎: 扫描/连接/GATT/图传状态机(11态)
│   ├── MeshProtocol.kt               #   协议编解码: v1~v3, 12种消息类型
│   ├── ImageRleEncoder.kt            #   RLE 游程编码 (1bpp, 与固件兼容)
│   └── MainActivity.kt               #   Compose UI: 扫描/拓扑/裁剪/预览/组播/日志
├── sle_uart.c                         # 🔧 SLE UART 桥接层入口
├── CMakeLists.txt                     # 🏗️ 构建配置（三种编译模式）
├── Kconfig                            # 🔧 编译选项定义（ePaper 引脚配置）
└── board.json                         # 📋 开发板引脚映射
```

---

## 🔨 优化与补丁索引

所有补丁和优化在代码中以 `P<N>`/`O<N>`/`F<N>` 注释标记，便于追溯和代码审查。

### 性能优化 (O 系列)

| 编号 | 名称 | 说明 | 相关文件 |
|:----:|------|------|---------|
| O1 | 流水线发送 | 窗口化批量发送，替代逐包等 ACK | `ble_gateway.c` |
| O2 | Turbo 模式 | 传输时动态降低 SLE 连接间隔 (50ms→10ms) | `mesh_transport.c` |
| O3 | 批量 TX | 一次 tick 发送多包，减少调度开销 | `ble_gateway.c` |
| O4 | 大包优化 | 单包载荷从 200B 提升到 480B，减少分包数 | `mesh_config.h` |
| O5 | 跳数自适应 | 1/2/3-hop 分别使用差异化 FC 参数 | `ble_gateway.c` |
| O6 | 动态 StartDelay | 基于路由表跳数动态计算 START 延迟 | `ble_gateway.c` |
| O8 | FC 高频 Tick | FC 活跃时主循环降至 5ms（常规 100ms）| `mesh_config.h` |
| O9 | Turbo OFF 延迟 | 成功后延迟 1s 广播 OFF，减少快速切换 | `ble_gateway.c` |

### 补丁修复 (P 系列)

| 编号 | 名称 | 说明 | 相关文件 |
|:----:|------|------|---------|
| P1 | 地址锁定 | 防止 HELLO 消息导致 neighbor addr 串台 | `mesh_transport.c` |
| P2 | 路由通知 | 断连时通知路由层清除经过该邻居的路由，加速收敛 | `mesh_transport.c` |
| P3 | Fallback 组网 | 孤立节点放宽地址大小限制，加速入网 | `mesh_transport.c` |
| P4 | Server 地址策略 | Server 端不从 SLE 地址推导 mesh_addr | `mesh_transport.c` |
| P6 | 三维僵尸检测 | RX 超时 / 发送失败 / 单向检测 三维判定 | `mesh_transport.c` |
| P7 | 快速僵尸检测 | 连续发送失败 ≥10 次即判定僵尸 | `mesh_transport.c` |
| P8 | conn_id 冲突防护 | 退避 ×4 + 冷却 30min + 上限 4 次 | `mesh_transport.c` |
| P10 | Notify 延迟 | 新连接等 MTU 协商完成 (3s) 后再发 Notify + 单向死亡检测 (20s) | `mesh_transport.c` |
| P11 | Exchange 重试 | 优雅处理 ssapc_exchange_info_req 瞬态失败 | `sle_uart_client.c` |
| P22 | 网络分裂自愈 | 双向连接消除 + 孤立释放 + 环路检测 | `mesh_transport.c` |
| P22c | 分区检查 | 唯一邻居 ≤1 持续 60s → 释放 Server 槽位 | `mesh_transport.c` |

### 防护策略 (F 系列)

| 编号 | 名称 | 说明 | 相关文件 |
|:----:|------|------|---------|
| F17 | 拓扑优化 | TOPO_RESP 新格式单播回复网关 | `mesh_forward.c` |
| F18 | 自发自收过滤 | hops=0 不发送 Turbo 帧 | `ble_gateway.c` |
| F19 | Turbo 乱序防护 | 序列号过滤旧 TURBO OFF 覆盖新 ON | `mesh_transport.c` |
| F30 | 帧级过滤 | 过滤传输后残留的旧消息帧，防幽灵重传 | `ble_gateway.c` |

---

## 🐛 调试技巧

### 串口日志

```bash
# 关键日志前缀（115200 baud）
[sle mesh]         # Mesh 核心模块（传输/路由/转发）
[sle uart server]  # SLE Server（广播/连接接入/Notify）
[sle uart client]  # SLE Client（扫描/连出/Write）
[ble gw]           # BLE Gateway 流控引擎
[img rx]           # 图片接收端
[wifi]             # WiFi SoftAP + Socket
```

### 常见日志解读

```
# ✅ 正常组网
[sle mesh] transport init ok
[sle mesh] my addr: 0xEBD8 (auto, from EFUSE)                  ← EFUSE 自动地址
[sle mesh] server connected: conn_id=0, total=1                 ← SLE 连接建立
[sle mesh] neighbor addr update: conn_id=0, 0x0000 -> 0xB3F1   ← 邻居地址解析
[sle mesh] HELLO sent, neighbors=2                               ← 心跳正常
[sle mesh] route add: dest=0x7A2C via 0xB3F1, hops=2           ← 2-hop 路由学习

# ✅ 组播传输（实测 6 节点）
[ble gw] MCAST START: 6 targets, total=10800B pkts=54
[ble gw] FC MCAST mode: 6 targets, using conservative params
[ble gw] MCAST RESULT from 0x1D22: status=0 (2/6 done)
[img rx] MCAST accepted: 240x360 total=10800B pkt=23 mode=0 xfer=FAST

# ✅ WiFi 图传
[wifi] SoftAP started: sle_gw_EBD8
[wifi] client connected, receiving 14B header...
[wifi] JPEG 800x480, data_size=62341, dst=0xFFFF (local)

# ⚠️ 需关注（自愈机制已自动处理）
[sle mesh] P7 zombie detected: conn_id=1, inactive 35000ms      ← 僵尸已清理
[sle mesh] P22c: releasing server slot for partition healing     ← 分裂自愈
[ble gw] FC MCAST RESULT timeout, round=1 (3/6 done)            ← 重试第1轮
[sle mesh] P8 conn_id conflict: backing off target 0xB3F1       ← 冲突退避

# ❌ 异常
[sle mesh] conn pool full                                        ← 连接池满
[sle mesh] DV route expired for dest 0x7A2C                      ← 路由超时自动清理
[img rx] CRC mismatch, retry_round=3                             ← 图传 CRC 校验失败
```

### 调试拓扑控制

强制指定连接拓扑用于隔离问题：
```c
// mesh/common/mesh_config.h（调试专用，生产环境必须设为 0x0000）
#define MESH_CONNECT_FILTER_ADDR    0xB3F1   // 仅连接此地址的节点
```

### 日志抑制

FC 传输期间自动抑制冗余日志（UART 打印阻塞 CPU 数毫秒，拖慢流控节奏）。
由 `g_mesh_log_suppress` 标志控制，FC 结束后自动恢复。

---

## ❓ 常见问题

<details>
<summary><b>Q: 最多支持多少个节点？</b></summary>

理论地址空间 65,533 个（0x0001~0xFFFD）。实际受限于：
- 单板最多 5 个并发 SLE 连接（1 Server + 4 Client，芯片硬限制）
- 路由表默认 128 条（`MESH_ROUTE_TABLE_SIZE` 可扩展）
- 帧去重缓存 256 条
- 已测试：**6 节点稳定运行**（1 跳/2 跳混合拓扑，含组播）

</details>

<details>
<summary><b>Q: 支持哪些图片格式？</b></summary>

三种编码格式，由 START 报文的 mode 字段指定：
| 模式 | 说明 | 适用场景 |
|------|------|---------|
| `0x00` RAW 1bpp | 黑白二值，无压缩 | 低延迟简单图形 |
| `0x01` RLE | 自研变长游程编码，压缩率 50–80% | 黑白图高压缩 |
| `0x02` JPEG | TJpgDec 解码 + Floyd-Steinberg 6 色抖动 | 高质量彩色图 |

</details>

<details>
<summary><b>Q: 支持哪些电子墨水屏？</b></summary>

当前适配 **7.3 寸六色 ePaper (800×480)**，通过 SPI + GPIO 驱动，支持黑/白/黄/红/蓝/绿六种颜色。
- `EPD_display_1bpp()`：1bpp 黑白显示
- `EPD_display_4bpp()`：4bpp 六色显示
- `jpeg_decode_stream_epd()`：JPEG 流式解码直出

修改 Kconfig 引脚定义和 `epaper.c` 初始化序列即可支持其他型号。

</details>

<details>
<summary><b>Q: 图片传输速度如何？</b></summary>

实测 SLE 2M PHY，Turbo 模式 (连接间隔 10ms) + AIMD 窗口 (最大 80 包)：
- **1 跳直连**：RAW 10.8KB ~2~4 秒，6 节点组播 ~5~8 秒
- **2 跳中继**：~6~10 秒
- **3 跳中继**：~12~18 秒
- **RLE 压缩** (~3KB)：1 跳 ~1~2 秒
- **JPEG 彩色** (~60KB)：1 跳 ~8~15 秒

</details>

<details>
<summary><b>Q: 手机和 PC 都能发图吗？</b></summary>

是的。网关同时支持两种入口：
1. **手机 BLE**：通过 GATT Write 发送命令和数据
2. **PC WiFi**：连接 SoftAP 热点，通过 TCP Socket (8080) 发送

两种入口有互斥保护，同一时刻仅一个通道活跃，避免数据冲突。

</details>

<details>
<summary><b>Q: 能移植到其他 HiSilicon 芯片吗？</b></summary>

核心 Mesh 协议栈仅依赖 OSAL 和 SLE API（`ssapc_`/`ssaps_` 前缀函数），理论上可移植到其他支持 SLE 的海思芯片（如 WS63E）。需适配：
- SLE 连接管理 API 接口
- GPIO/SPI 引脚配置
- OSAL tick 频率（当前 10ms/jiffy）
- WiFi SoftAP API（如目标芯片支持）

</details>

<details>
<summary><b>Q: 组网失败，节点无法发现彼此？</b></summary>

1. 确认所有节点烧录的是**同一版本固件**
2. 检查串口是否打印 `server connected`（SLE 连接建立）
3. 使用 `MESH_CONNECT_FILTER_ADDR` 强制点对点连接，排查问题
4. 确认 `MESH_ADV_NAME_PREFIX = "sle_mesh_"`（双端必须一致）
5. 检查节点间距离（SLE 2M PHY 建议 < 10 米室内）
6. 等待 30 秒让 P3 Fallback 放宽连接限制

</details>

<details>
<summary><b>Q: 如何调试路由问题？</b></summary>

1. 串口搜索 `route add`/`route expired`/`link break` 追踪路由变化
2. 使用手机 App 或 PC (WiFi: `0xFD 0x03`) 发送拓扑查询查看全网拓扑
3. 在 `mesh_config.h` 中设置 `MESH_CONNECT_FILTER_ADDR` 强制线性拓扑
4. DV 路由通过 HELLO 自动学习，超时 = 4×HELLO_INTERVAL (20s)
5. 检查节点是否在 HELLO 日志中可见（确认邻居连接正常）

</details>

<details>
<summary><b>Q: 网络分裂后能自动恢复吗？</b></summary>

是的。系统内置多层自愈机制：
- **P22a**: 检测到双向连接后自动消除冗余方向
- **P22c**: 孤立节点（唯一邻居 ≤1 持续 60s）主动释放 Server 槽位
- **P22d**: 环路连接主动断开释放槽位
- **P3**: 邻居不足时放宽连接限制，允许反向建连
- **分区桥接**: 邻居 <3 持续 2 分钟后主动尝试跨分区连接

</details>

---

## 🔬 与主流 Mesh 网络技术对比

### 综合对比表

| 维度 | **本项目 (SLE Mesh)** | **BLE Mesh (SIG)** | **Zigbee Mesh** | **Thread (OpenThread)** | **Wi-Fi Mesh (ESP-MDF 等)** |
|------|:---------------------:|:------------------:|:---------------:|:----------------------:|:--------------------------:|
| **射频协议** | SparkLink SLE 2M | BLE 5.0 | IEEE 802.15.4 | IEEE 802.15.4 | Wi-Fi 802.11n/ac |
| **PHY 速率** | 2 Mbps | 1/2 Mbps | 250 kbps | 250 kbps | 72~866 Mbps |
| **路由方式** | 主动式 DV (距离向量) | Managed Flooding (洪泛) | AODV / 树形 | RPL (目的导向 DAG) | 树形 / 链式 |
| **路由开销** | 低（仅 HELLO 广播） | 极高（每包全网洪泛）| 中（按需 RREQ）| 中（DIO/DAO 维护）| 低 |
| **单播效率** | ✅ 逐跳定向转发 | ❌ 洪泛转发 | ✅ 逐跳转发 | ✅ 逐跳转发 | ✅ 逐跳转发 |
| **多跳数据** | ✅ 单播+广播+组播 | ✅ (洪泛) | ✅ | ✅ | ✅ |
| **大数据传输** | ✅ AIMD FC 引擎 (96KB) | ❌ (仅短消息) | ❌ (仅短帧) | ❌ (小包为主) | ✅ (原生 TCP) |
| **图像传输** | ✅ 自研 FC + 3 种编码 | ❌ | ❌ | ❌ | ✅ (HTTP/TCP) |
| **拥塞控制** | ✅ AIMD + 慢启动 + 跳数自适应 | ❌ | ❌ | ❌ | ✅ (TCP 内置) |
| **可靠补包** | ✅ 位图精确重传 (200包) | ❌ | ❌ | ❌ | ✅ (TCP 重传) |
| **组播可靠性** | ✅ 独立位图补包 | ❌ (尽力而为) | ❌ | ✅ (MPL) | 部分 |
| **WiFi 入口** | ✅ SoftAP + TCP 8080 | ❌ | ❌ | ❌ (需 Border Router) | ✅ (原生) |
| **BLE 入口** | ✅ GATT 手机直连 | ✅ (原生) | ❌ (需网关) | ❌ (需网关) | ❌ (需网关) |
| **网络自愈** | ✅ P3+P22 多层自愈 | 部分 (Friend 节点) | 部分 | ✅ (REED/Router) | 部分 |
| **功耗特性** | 中（SLE 低功耗模式可选）| 低（LPN 模式）| 极低（睡眠调度）| 低（SED 模式）| 高 |
| **零配置部署** | ✅ 同固件自动角色协商 | 需 Provisioner 配网 | 需 Coordinator | 需 Commissioner | 需配置 |
| **图像编码** | RAW / RLE / JPEG 6色 | N/A | N/A | N/A | 原生支持 |
| **开源程度** | ✅ 完整自研协议栈 | 芯片厂商 SDK | 芯片厂商 SDK | ✅ OpenThread | 部分 (ESP-MDF) |
| **典型节点数** | 6~128 (已测 6) | 数百 | 数百 | 数百 | 数十 |
| **典型延迟** | 2~18s (图传) | <100ms (短消息) | <100ms | <100ms | <50ms |
| **芯片要求** | HiSilicon H3863 (SLE) | BLE 5.0 SoC | 802.15.4 SoC | 802.15.4 SoC | Wi-Fi SoC |

### 核心优势分析

#### 🏆 优势一：星闪 SLE 高速率 + 低延迟

SLE (SparkLink Lite Edition) 拥有 **2 Mbps PHY 速率**，相比 Zigbee/Thread 的 250 kbps 高出 **8 倍**。这使得 SLE Mesh 在大数据量传输（如图片）场景下具有显著优势：

| 场景 | SLE Mesh (2M) | Zigbee (250k) | Thread (250k) | BLE Mesh (1M) |
|------|:------------:|:------------:|:------------:|:------------:|
| 10KB 图片传输 | ~2-4s | ~30s+ (理论) | ~30s+ (理论) | 不支持 |
| 60KB JPEG 传输 | ~8-15s | 不实际 | 不实际 | 不支持 |
| 96KB 大图传输 | ~15-25s | 不实际 | 不实际 | 不支持 |

#### 🏆 优势二：自研 AIMD 流控引擎 —— Mesh 网络的 "TCP"

本项目是目前已知唯一在**无线 Mesh 网络中实现了完整类 TCP 拥塞控制**的开源方案。主流 Mesh 协议（BLE Mesh / Zigbee / Thread）均面向短消息设计，缺乏大数据可靠传输机制：

- **AIMD 窗口控制**：借鉴 TCP 拥塞控制，窗口范围 8~80，慢启动 + 加性增乘性减
- **CHECKPOINT 分段检查点**：每个窗口结束后主动查询接收状态
- **位图精确补包**：25 字节位图覆盖 200 包，仅重传丢失包，无需全量重传
- **跳数自适应**：1/2/3/5+ 跳分别使用差异化参数，自动匹配网络条件

#### 🏆 优势三：BLE + SLE + WiFi 三射频融合

在单芯片 (H3863) 上同时支持三种无线协议，提供最灵活的接入方式：
- **BLE 5.0**：手机直连，无需额外网关硬件
- **SLE 2M**：Mesh 骨干网，高速率低延迟
- **WiFi SoftAP**：PC 高速批量传输入口

相比之下，Zigbee/Thread 需要额外的 Border Router 或网关才能与手机/PC 通信。

#### 🏆 优势四：零配置 + 树形拓扑自构建

- **所有节点烧同一固件**，上电自动协商角色（Gateway/Relay/Receiver）
- **GW_CLAIM 协议**自动构建以网关为根的树形拓扑，避免 BLE Mesh 的 Provisioner 配网流程
- **层级级联激活**确保拓扑有序建立，避免启动冲突

相比 BLE Mesh 需要 Provisioner 配网、Zigbee 需要 Coordinator 建网、Thread 需要 Commissioner 注册，本项目的部署成本最低。

#### 🏆 优势五：三级图像编码 + 流式解码

专为电子墨水屏场景设计的图像处理管线，在 ~143KB 堆内存中实现：
- **RAW 1bpp**：零延迟直驱
- **RLE 压缩**：50-80% 压缩率，流式解码
- **JPEG 六色抖动**：Floyd-Steinberg 误差扩散，52KB 工作内存，零堆分配

这是其他 Mesh 方案完全不具备的垂直应用能力。

#### ⚠️ 已知局限

- **生态成熟度**：SLE/星闪生态尚处于早期阶段，芯片选择有限（目前仅 H3863 系列），而 Zigbee/Thread/BLE Mesh 已有数百款芯片支持
- **大规模验证**：已测试 6 节点稳定运行，32+ 节点的大规模组网尚待进一步验证
- **功耗优化**：当前未深度优化低功耗模式，Zigbee/Thread 在电池供电场景下功耗表现更优
- **标准化**：本项目为自研协议栈，非标准化协议，跨厂商互操作依赖开源共建

---

## 🤝 Contributing

欢迎贡献代码！优先方向包括：

- 🧪 更多节点规模（8~32 节点）压力测试与性能数据
- 📱 配套 [MeshGateway App](https://github.com/time2024/MeshGatewayAPP) 功能完善（iOS 版 / Flutter 跨平台）
- 💻 PC 端配套工具（Python GUI：图片选择 + 拓扑可视化 + 批量传输）
- 🎨 更多墨水屏型号适配（灰度/更大分辨率/柔性屏）
- 🔋 低功耗优化（SLE 超低功耗模式 + LiteOS tickless 休眠）
- 📊 实时拓扑可视化 Web 监控工具
- 🌐 English documentation 完善
- 🧩 移植到其他 SLE / NearLink 芯片
- 🔒 安全增强（加密传输 / 设备认证 / 固件 OTA）

**提交规范：**
- 代码风格与现有代码一致（函数注释参考 `mesh_config.h` 格式）
- 关键修改在代码中以 `/* Pxx: 说明 */` 或 `/* Oxx: 说明 */` 标注
- 补充串口日志示例便于验证
- 涉及协议变更需同步更新本 README 技术文档

请提交 [Issue](https://github.com/time2024/sle-mesh-networking/issues) 或 [Pull Request](https://github.com/time2024/sle-mesh-networking/pulls)。

---

## 📄 License

本项目基于 [Apache License 2.0](LICENSE) 开源。

依赖的 HiSilicon BearPi SDK 部分代码受其原始许可证约束，详见各文件头部声明。

---

## ⭐ Star History

如果这个项目对你有帮助，请给个 Star 支持一下！它是国内首个开源的星闪 SLE Mesh 自组网实现。

[![Star History Chart](https://api.star-history.com/svg?repos=time2024/sle-mesh-networking&type=Date)](https://star-history.com/#time2024/sle-mesh-networking&Date)

---

<p align="center">
  <b>🌐 让星闪 Mesh 组网变得简单 · Making NearLink Mesh Simple</b><br>
  <sub>Made with ❤️ for the NearLink / SparkLink open-source community</sub>
</p>
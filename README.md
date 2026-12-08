# Pointwise-delivery slave front-end

单输入口、多从设备的请求前端。核心问题：同一输入口连续访问两个从设备时，
慢从设备的响应可能比快从设备晚回来，后一笔（快）数据绝不能被贴上前一笔
（慢）的地址。本设计保证**响应严格按请求次序交付**，且每个从设备至多有
一笔未完成请求。

## 目录结构

```
rtl/
  slave_dispatch_frontend.v   设计本体（Verilog-2001，纯同步，无锁存器）
  latency_slave.v             可配延迟的从设备行为模型，带"重叠请求"断言
tb/
  tb_frontend.v               自检查测试台（5 个场景，25 笔请求）
synth/
  synth_frontend.ys           yosys 综合脚本 + 无锁存器门级检查
sim/                          仿真产物（sim.out / wave.vcd）
Makefile                      sim / wave / synth 目标
```

## 微架构

```
                         ┌──────────────────────────────────────┐
 req_valid/ready  ─────▶ │ 地址译码 ──▶ 每从设备状态槽 IDLE/WAIT/DONE │
 req_addr/wdata          │              │                        │
                         │         重排序 FIFO（按请求次序）         │ ──▶ resp_*（按序）
                         └──────────────┴────────────────────────┘
                          每从设备独立请求脉冲 / 独立响应数据线
```

- **每从设备一个状态槽**
  - `IDLE`：无未完成请求，可接受新请求
  - `WAIT`：请求已发出，等待从设备响应
  - `DONE`：响应已回收并暂存，排在 FIFO 队头之后等待按序交付
- **重排序 FIFO**：每接受一笔请求就压入一条记录（从设备号或立即错误标记）。
  队头只有在"错误条目"或"对应槽位为 DONE"时才能弹出。快设备先完成就在
  `DONE` 里等着，慢设备未完成前队头不动，从根本上杜绝地址/数据错配。
- **地址未命中**：产生立即错误条目进入 FIFO，**不产生任何下游请求脉冲**，
  但同样参与排序。
- **每从设备至多一笔未完成**：目标槽非 `IDLE` 时 `req_ready` 拉低（背压），
  结构上不可能发出第二笔。
- **响应侧背压**：`resp_ready=0` 时队头不弹、槽位保持 `DONE`，释放后按序排空。

### 时序与吞吐

- 请求接受与下游发射同拍组合产生；FIFO 队头组合读出，弹出与握手同拍，
  不会跳过或重复任何条目。
- 无背压、从设备及时响应时：**每拍接受一笔请求、每拍交付一笔响应**
  （测试台 phase 3 实测 4 笔接受 4 拍、8 拍连续退休）。

## 接口要点

| 信号 | 说明 |
|---|---|
| `req_valid/ready` | 输入请求 valid/ready，目标从设备忙或 FIFO 满时 ready 拉低 |
| `resp_valid/ready` | 按请求次序的响应，错误响应 `resp_error=1`、`resp_rdata=0` |
| `slv_req_valid[NS]` | 每从设备单周期请求脉冲，严格 one-hot |
| `slv_resp_rdata[NS*DW]` | 每从设备独立响应数据线，不同从设备同拍响应互不污染 |

参数：`NS`（1..4）、`AW`、`DW`、`FIFO_DEPTH`（≥2）、`BASE0..3` 译码基地址。
默认按 4KB 页译码（比较 `addr[AW-1:12]`）。

## 仿真场景（tb/tb_frontend.v）

1. **快设备超前慢设备**：slave0 延迟 5 拍、slave1/2 延迟 1 拍；监视器显式
   捕获"slave0 仍 WAIT 时快设备已 DONE"，响应仍按请求次序退休；并验证对
   忙从设备的第二笔请求被背压。
2. **地址未命中**：两笔非法地址返回错误、下游脉冲计数增量为 0，排序不乱。
3. **满吞吐**：4 个 1 拍延迟从设备轮转，4 笔接受恰好 4 拍、8 拍连续退休。
4. **同从设备背靠背**：第二笔在槽位释放前被 gate，释放后按序完成。
5. **响应背压**：先堵 `resp_ready`，三笔全部保持，释放后按序排空。

从设备模型内置断言：忙时再收到请求即累加 `violation_count`，测试结束
统一检查（实测 0 违规）。

## 运行

```bash
# 仿真（Icarus Verilog）
iverilog -g2001 -Wall -o sim/sim.out rtl/*.v tb/tb_frontend.v
vvp sim/sim.out            # 末尾应打印 TEST PASSED
vvp sim/sim.out +dump      # 额外生成 sim/wave.vcd

# 综合 + 无锁存器检查（yosys）
yosys -s synth/synth_frontend.ys
grep -c DLATCH synth/slave_dispatch_frontend_gate.v   # 必须为 0
```

安装了 make 的环境可直接 `make sim` / `make wave` / `make synth`。

## 综合结果（yosys 0.23，默认参数）

- 门级网表 DLATCH 单元数：**0**（综合日志对每个信号均报告 "No latch inferred"）
- 时序单元：426 个 `$_DFFE_*`（全部带异步复位），其余为组合逻辑
- 无锁存器的编码保证：所有存储元素都在同一个 `posedge clk / negedge rst_n`
  块内赋初值；所有组合逻辑（译码、ready、请求脉冲、输出 mux）在 `always @(*)`
  内全分支完整赋值

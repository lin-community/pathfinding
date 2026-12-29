# pathfinding

[English](README.md) | 简体中文

纯 Lin 零依赖二维网格寻路库，面向 [Lin](https://github.com/linlang-dev/lin) `>=0.22.0`，无 IO/时钟依赖，可直接编译至 `native`、`wasm32` 与 `js`。

## 安装

```toml
[dependencies]
"lin-community/pathfinding" = "0.1.6"
```

要求 Lin `>=0.22.0-rc.1`。

## 核心特性

- **等权与加权网格（`GridMap`）**：扁平行主序障碍字节与 `F64` 代价权重，同时提供检查式接口（`TrySetBlocked`、`TrySetCost`）与安全忽略越界的快捷接口（`SetBlocked`、`SetCost`）；自动维护 `MinCost()` 确保启发函数始终可采纳；内置 `MAX_GRID_CELLS`（4096 × 4096）分配前预算校验。
- **Dijkstra 与 A\*（`FindDijkstra`、`FindAStar`）**：支持 4/8 方向移动、`allowCornerCutting` 斜切开关、`maxNodesExpanded` 展开上限、带索引的四叉最小堆、零 `unsafe` `@NoGC` 等权 A\* 快路径（惰性删除单键四叉最小堆 + 原地 `-1.0` 关闭标记），以及基于代际时间戳（`O(1)` 重置）的可复用工作区 `PathWorkspace`。
- **跳点搜索（`FindJps`）**：无递归迭代实现，支持严格禁止斜切穿墙与允许斜切两种模式，并将跳点区间展开为逐格合法路径；遇到权重图或 4 方向查询时自动无缝回退至 `FindAStar`。
- **流场（`BuildFlowField`、`BuildFlowFieldInto`）**：反向 Dijkstra 积分距离场与单位方向向量场，适合多智能体共用同一目标点，内置 `TracePath` 沿场追踪。
- **视线路径平滑（`HasLineOfSight`、`SmoothPath`、`SmoothPathWithOptions`）**：整数 supercover Bresenham 视线检测（严格防斜切穿墙），结合指数探测 + 二分搜索的快速锚点平滑与预分配输出缓冲。
- **稳态零堆分配**：`FindAStarInto`、`FindJpsInto`、`FindDijkstraInto`、`BuildFlowFieldInto` 均支持复用 `PathWorkspace` 预分配缓冲（基准测试实测 `0 B/op`、`0 allocs/op`）。
- **纯 Lin 可移植**：零外部依赖、零 `unsafe`，不包含任何 `std.net`、`std.fs`、`std.time` 导入。

## 快速开始

```lin
import pathfinding

pub fun Example() {
	var map = match pathfinding.GridMap.New(32i32, 32i32) {
		.Ok(m) => m
		.Err(_) => return
	}
	map.SetBlockedRect(10i32, 0i32, 10i32, 20i32, true)
	map.SetCost(15i32, 22i32, 3.0) // 权重图上 FindJps 会自动回退到 A*

	let opts = pathfinding.PathOptions{
		allowDiagonal: true
		allowCornerCutting: false
		maxNodesExpanded: 1000000
	}
	var ws = pathfinding.PathWorkspace.WithCapacity(32i32, 32i32)
	let start = pathfinding.GridPos.New(2i32, 2i32)
	let goal = pathfinding.GridPos.New(28i32, 28i32)

	match pathfinding.FindAStar(map, start, goal, opts, var ws) {
		.Some(path) => {
			let smooth = pathfinding.SmoothPath(map, path)
			_ = smooth
		}
		.None => {}
	}

	let field = pathfinding.BuildFlowField(map, goal, opts)
	let steered = field.TracePath(start, 256)
	_ = steered
}
```

## API 概览

| 符号 | 说明 |
| --- | --- |
| `PathErrorKind` / `PathError` | 结构化错误分类（`InvalidGrid`、`OutOfBounds`、`LimitExceeded`）。 |
| `GridPos` | 二维整数网格坐标（`x: I32`、`y: I32`）。 |
| `PathOptions` | 搜索配置：`allowDiagonal`、`allowCornerCutting`、`maxNodesExpanded`。 |
| `GridMap` | `New`、`SetBlocked`、`TrySetBlocked`、`SetBlockedRect`、`SetCost`、`TrySetCost`、`IsBlocked`、`InBounds`、`CostAt`、`IsUniform`、`MinCost`、`CanStep`。 |
| `PathWorkspace` | 可复用预分配工作区（`New`、`WithCapacity`、`EnsureCapacity`、`LastExpanded`、`LastCost`、`LastLimitExceeded`）。 |
| `FindAStar` / `FindAStarInto` | 最优 A\* 寻路（八角/曼哈顿启发函数自动乘以 `MinCost()`）。 |
| `FindJps` / `FindJpsInto` | 迭代式 JPS 寻路（等权 8 方向加速；权重/4 方向自动回退 A\*）。 |
| `FindDijkstra` / `FindDijkstraInto` | 最优 Dijkstra 最短路搜索（`h = 0`）。 |
| `FlowField` / `BuildFlowField` / `BuildFlowFieldInto` | 目标积分距离场、方向场及 `TracePath` 追踪。 |
| `HasLineOfSight` / `SmoothPath` / `SmoothPathWithOptions` | Supercover 视线检测与快速路径平滑。 |
| `PathCost` / `ValidatePath` | 精确路径总代价计算与逐格合法性校验。 |

## 性能基线

Apple Silicon（`aarch64-macos`，`Lin 0.22.0-rc.1`，`lin bench --opt speed --samples 5 --time 300ms .`）`0.1.5` 与 `0.1.6`（全仓 `0 unsafe` 惰性删除四叉最小堆、原地 `-1.0` 关闭标记、寄存器传递 JPS 扫描与共线快进视线平滑）前后对比：

| 基准项 | `0.1.5` 中位数（分配） | `0.1.6` 中位数（分配） | 提速 |
| --- | ---: | ---: | ---: |
| `BenchFlowField128` | `2.6 ms`（`0 B / 0`） | **`1.0 ms`**（`0 B / 0`） | **2.60x** |
| `BenchJps256` | `394.0 us`（`0 B / 0`） | **`297.6 us`**（`0 B / 0`） | **1.32x** |
| `BenchAStar256` | `11.6 ms`（`0 B / 0`） | **`9.0 ms`**（`0 B / 0`） | **1.29x**（`1 -> 0 unsafe`） |
| `BenchSmoothPath` | `181.3 us`（`940 B / 4a`） | **`145.2 us`**（`508 B / 2a`） | **1.25x**（分配减少 `2.0x`） |

在同一张 256 × 256 梳状迷宫上，`BenchJps256` 较 `BenchAStar256` 快约 30 倍；`BenchSmoothPath` 的少量分配仅来自返回的平滑路径 `List[GridPos]`。

## 已知限制

- 仅支持二维规则矩形网格，不包含 NavMesh 三角网格、六边形网格或动态 RVO/ORCA 避障。
- 跳点搜索（`FindJps`）仅加速等代价（`1.0`）的八方向网格；存在权重地形或关闭斜向移动时自动回退至 `FindAStar`。
- `SmoothPath` 仅基于障碍几何做视线平滑，在权重图上不保证绕开高代价地形格。
- 浮点代价统一采用 `F64`；跨平台回归对拍建议使用容差（如 `1e-9`）。
- `PathWorkspace` 不做内部锁同步，多协程并发寻路时应为每个协程分配独立的工作区实例。

## 许可证

Apache-2.0，详见 [LICENSE](LICENSE)。

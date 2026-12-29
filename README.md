# pathfinding

English | [简体中文](README.zh-CN.md)

Pure-Lin zero-dependency 2D grid pathfinding library targeting [Lin](https://github.com/linlang-dev/lin) `>=0.22.0` (`native`, `wasm32`, and `js`).

## Installation

```toml
[dependencies]
"lin-community/pathfinding" = "0.1.6"
```

Requires Lin `>=0.22.0-rc.1`.

## Features

- **Uniform & Weighted Grids (`GridMap`)**: flat row-major obstacle flags and `F64` traversal cost multipliers with checked (`TrySetBlocked`, `TrySetCost`) and infallible (`SetBlocked`, `SetCost`) APIs, automatic `MinCost()` tracking for admissible heuristics, and `MAX_GRID_CELLS` (4096 × 4096) pre-allocation budget checks.
- **Dijkstra & A\* (`FindDijkstra`, `FindAStar`)**: 4- and 8-directional movement, configurable corner-cutting (`allowCornerCutting`), `maxNodesExpanded` guard, indexed 4-ary min-heap, zero-`unsafe` `@NoGC` uniform A\* fast path with lazy-deletion single-key 4-ary heap and in-place `-1.0` closed sentinel, and caller-reusable `PathWorkspace` buffers with generation-stamped `O(1)` reset.
- **Jump Point Search (`FindJps`)**: iterative (recursion-free) JPS for uniform-cost 8-directional grids supporting both strict no-corner-cutting and corner-cutting rules, expanding jump segments into cell-by-cell legal paths. Automatically falls back to A\* on weighted or 4-directional grids.
- **Flow Field (`BuildFlowField`, `BuildFlowFieldInto`)**: reverse Dijkstra integration distance and unit direction grid for many-to-one steering, including `TracePath`.
- **Line-of-Sight Smoothing (`HasLineOfSight`, `SmoothPath`, `SmoothPathWithOptions`)**: integer supercover Bresenham LOS with strict corner-cutting prevention, exponential + binary galloping waypoint reduction, and pre-sized output buffers.
- **Zero-Allocation Steady State**: `FindAStarInto`, `FindJpsInto`, `FindDijkstraInto`, and `BuildFlowFieldInto` reuse `PathWorkspace` scratch buffers (`0 B/op`, `0 allocs/op` in benchmarks).
- **Portable & Pure Lin**: zero external dependencies, zero `unsafe`, and no `std.net`, `std.fs`, or `std.time` imports.

## Quick Start

```lin
import pathfinding

pub fun Example() {
	var map = match pathfinding.GridMap.New(32i32, 32i32) {
		.Ok(m) => m
		.Err(_) => return
	}
	map.SetBlockedRect(10i32, 0i32, 10i32, 20i32, true)
	map.SetCost(15i32, 22i32, 3.0) // triggers A* fallback in FindJps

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

## API Overview

| Symbol | Purpose |
| --- | --- |
| `PathErrorKind` / `PathError` | Structured error kinds (`InvalidGrid`, `OutOfBounds`, `LimitExceeded`). |
| `GridPos` | Integer 2D coordinate (`x: I32`, `y: I32`). |
| `PathOptions` | `allowDiagonal`, `allowCornerCutting`, `maxNodesExpanded`. |
| `GridMap` | `New`, `SetBlocked`, `TrySetBlocked`, `SetBlockedRect`, `SetCost`, `TrySetCost`, `IsBlocked`, `InBounds`, `CostAt`, `IsUniform`, `MinCost`, `CanStep`. |
| `PathWorkspace` | Reusable scratch buffers (`New`, `WithCapacity`, `EnsureCapacity`, `LastExpanded`, `LastCost`, `LastLimitExceeded`). |
| `FindAStar` / `FindAStarInto` | Optimal A\* path search with octile/Manhattan heuristic scaled by `MinCost()`. |
| `FindJps` / `FindJpsInto` | Iterative JPS on uniform 8-direction grids (auto-fallback to A\* on weighted/4-direction grids). |
| `FindDijkstra` / `FindDijkstraInto` | Optimal Dijkstra shortest-path search (`h = 0`). |
| `FlowField` / `BuildFlowField` / `BuildFlowFieldInto` | Integration distance + unit direction grid and `TracePath`. |
| `HasLineOfSight` / `SmoothPath` / `SmoothPathWithOptions` | Supercover LOS test and galloping path smoothing. |
| `PathCost` / `ValidatePath` | Exact path cost evaluation and step-by-step legality verification. |

## Performance Baselines

Apple Silicon (`aarch64-macos`, `Lin 0.22.0-rc.1`, `lin bench --opt speed --samples 5 --time 300ms .`) before (`0.1.5`) vs after (`0.1.6`, `0 unsafe` lazy-deletion 4-ary heaps, in-place `-1.0` closed sentinel, register-carried JPS scans, and collinear-skip LOS smoothing):

| Benchmark | `0.1.5` Median (allocs) | `0.1.6` Median (allocs) | Speedup |
| --- | ---: | ---: | ---: |
| `BenchFlowField128` | `2.6 ms` (`0 B / 0`) | **`1.0 ms`** (`0 B / 0`) | **2.60x** |
| `BenchJps256` | `394.0 us` (`0 B / 0`) | **`297.6 us`** (`0 B / 0`) | **1.32x** |
| `BenchAStar256` | `11.6 ms` (`0 B / 0`) | **`9.0 ms`** (`0 B / 0`) | **1.29x** (`1 -> 0 unsafe`) |
| `BenchSmoothPath` | `181.3 us` (`940 B / 4a`) | **`145.2 us`** (`508 B / 2a`) | **1.25x** (`2.0x` fewer allocs) |

`BenchJps256` runs ~30× faster than `BenchAStar256` on the same 256 × 256 comb maze by jumping across uniform corridors. `BenchSmoothPath` allocates only for the returned smoothed `List[GridPos]`.

## Known Limitations

- Supports 2D regular rectangular grids only (no NavMesh triangulation, hex grids, or dynamic RVO/ORCA avoidance).
- Jump Point Search (`FindJps`) only accelerates uniform-cost (`1.0`) 8-directional grids; weighted grids and 4-directional queries automatically fall back to `FindAStar`.
- `SmoothPath` performs geometric obstacle line-of-sight smoothing only; on weighted grids it does not preserve minimum traversal cost around high-cost terrain tiles.
- Floating-point path costs use `F64`; cross-platform cost comparisons should use a small epsilon (e.g. `1e-9`).
- `PathWorkspace` is not synchronized for concurrent mutation; give each coroutine its own independent workspace.

## License

Apache-2.0. See [LICENSE](LICENSE).

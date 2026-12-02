# 校园最短路径导航系统（整理版 · C++）

把原来「数据散在 .txt / 硬编码在 C++ 代码里」的校园导航，重新整理成一套干净、前后端分离的结构：

- 两张图的数据全部存成 **CSV**（不再是 .txt 或写死在代码里）；
- **一个 C++ 程序** 同时是「算法主体」和「后端服务器」：读 CSV、建图、跑 Dijkstra；
- **一个 HTML 网页** 只负责画图展示，**不含任何算法**，路径全靠向后端请求。

## 架构（前后端分离）

```
浏览器（campus_map.html，只画图，无算法）
        │  fetch /data（要图数据）  /route（要路径）
        ▼
main.exe --serve（C++：读 CSV → 邻接表 → Dijkstra → 返回 JSON）
```

**好处**：Dijkstra 只写一遍（C++），网页不重复实现算法，改数据/改算法都只在 C++ 一处改。

## 目录结构

```
校园最短路径导航系统—new/
├── main.cpp                # C++ 主程序：读 CSV → Dijkstra → 查询/自检/导出/HTTP 服务
├── main.exe                # 编译好的程序
├── campus_map.html         # 前端网页（只画图，向后端要数据/结果，双击不能直接用了）
├── data/                   # 两张图的数据（核心）
│   ├── outdoor_nodes.csv   # 室外图：节点（路口/地点/正门，含 38号宿舍楼 地点）
│   ├── outdoor_edges.csv   # 室外图：边（道路/接入/正门）
│   ├── indoor_nodes.csv    # 教学楼图：节点（A/B/C 三栋、5 层，真实拓扑）
│   └── indoor_edges.csv    # 教学楼图：边（走廊/房间/楼梯电梯/连廊）
└── README.md
```

## 两张图分别是什么

| 图 | 规模 |
|---|---|
| 室外图 | 21 节点 / 45 边 |
| 教学楼图 | 649 节点 / 769 边 |

两张图合起来是 **一张统一加权无向图**：667 节点 / 814 边，全连通。

## 怎么用

```bash
# 1. 编译（main.exe 已编译好，可直接用；Windows 下需加 -lws2_32）
g++ -std=c++11 main.cpp -o main.exe -lws2_32

# 2. 自检：权值非负 + 连通性 + 路径累加对拍
main.exe --selftest

# 3. 命令行查一条（用编号最稳：LIB / A105 / C05）
main.exe LIB A-F1-A105

# 4. 交互式查询（可输中文名）
main.exe

# 5. 【网页版】启动后端服务器，再用浏览器打开 http://localhost:8080/
main.exe --serve
```

打开网页后：顶部切换「总览 / 室外 / 教学楼」，选楼栋楼层，点地图或输名称选起终点，点「开始导航」。路径是 **C++ 后端实时算出来**的，网页只是把结果画出来。

## CSV 字段说明

**节点表**（`*_nodes.csv`）：`node_id, name, type, x, y, floor, selectable`

| 列 | 含义 |
|---|---|
| node_id | 全局唯一编号（如 `A-F1-C05`、`LIB`、`D38-GATE`） |
| name | 中文名 |
| type | 类别：road/place/gate/corridor/room/stair/elevator/wc/exit/platform |
| x, y | 绘图坐标（不参与算路） |
| floor | 楼层（室外表无此列） |
| selectable | 能否当起终点（1=能，仅用于显示，不限制查询） |

**边表**（`*_edges.csv`）：`from_id, to_id, weight, kind`

| 列 | 含义 |
|---|---|
| from_id, to_id | 两端节点编号（无向，顺序无所谓） |
| weight | 权值（米，≥0） |
| kind | 类别：road/access/corridor/room/vertical/bridge/gate |

## 说明与注意

- 结构来自真实资料（教学楼 A/B/C 三栋、5 层拓扑、房间号、楼梯/电梯/卫生间照平面图转录）；
- **距离数值仍是「等效米」占位**（楼梯爬升、电梯等待折算成米），非实测，正式使用前需替换 `data/*.csv` 里的 weight；
- 改数据直接编辑 CSV，然后重启 `main.exe --serve`（或重新跑查询）即生效，代码不用动。

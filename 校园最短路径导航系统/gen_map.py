# -*- coding: utf-8 -*-
"""由 campus_nav.exe --export 生成的 map_export.txt 生成交互式校园地图 HTML。

v2.1 修正：地点、路口、名称、图上编号、坐标、边权全部来自导出文件，
不再在本脚本里重复维护一份 PLACES / ROADS 硬编码表，消除「C++ 与页面
两份数据不一致」「扩展节点在页面上没有坐标 / 名称」的问题。
路径分段端点改用内部编码（fromCode / toCode）映射坐标，不再按中文名反查。
"""
import json, math, os, heapq

BASE = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.join(BASE, "map_export.txt")

# 与 campus_nav.cpp 的 MAP_X / MAP_Y 保持一致
MAP_X, MAP_Y = 100.0, 60.0

nodes = {}
edges = []
with open(SRC, encoding="utf-8") as f:
    for line in f:
        t = line.split()
        if not t or t[0].startswith("#"):
            continue
        # NODE <code> <name tokens...> <x> <y> <mapNo> <kind> <selectable>
        if t[0] == "NODE" and len(t) >= 8:
            code = t[1]
            x, y, mapNo, kind, sel = (float(t[-5]), float(t[-4]),
                                     t[-3], int(t[-2]), int(t[-1]))
            name = " ".join(t[2:-5]).replace("_", " ")
            nodes[code] = {"name": name, "x": x, "y": y,
                           "mapNo": "" if mapNo == "-" else mapNo,
                           "kind": kind, "selectable": sel == 1}
        elif t[0] == "EDGE" and len(t) == 4:
            edges.append((t[1], t[2], float(t[3])))

# VKind: K_POI=0, K_ROAD=1, K_GATE=2, K_ENTRANCE=3, K_HALL=4 ...
places = [c for c, v in nodes.items() if v["selectable"]]
roads = [c for c, v in nodes.items() if v["kind"] == 1]
COORD = {c: (v["x"], v["y"]) for c, v in nodes.items()}
NAME = {c: v["name"] for c, v in nodes.items()}

adj = {}
for a, b, w in edges:
    adj.setdefault(a, []).append((b, w))
    adj.setdefault(b, []).append((a, w))


def dijkstra(s):
    dist = {s: 0.0}
    pre = {}
    pq = [(0.0, s)]
    while pq:
        d, u = heapq.heappop(pq)
        if d > dist.get(u, 1e18) + 1e-9:
            continue
        for v, w in adj.get(u, []):
            nd = d + w
            if nd < dist.get(v, 1e18) - 1e-9:
                dist[v] = nd
                pre[v] = u
                heapq.heappush(pq, (nd, v))
    return dist, pre


def trace(s, t, pre):
    if s == t:
        return [s]
    if t not in pre:
        return []
    p = [t]
    while p[-1] != s:
        p.append(pre[p[-1]])
    return p[::-1]


def edge_w(u, v):
    return next(w for x, w in adj[u] if x == v)


# 分段显示只保留「可选地点 / 路口」这类室外可见节点，室内节点权值累加到相邻段
VISIBLE = set(places) | set(roads)
paths = {}
for s in places:
    dist, pre = dijkstra(s)
    for t in places:
        key = s + "|" + t
        if s == t:
            paths[key] = {"dist": 0.0, "segs": []}
            continue
        if t not in dist:
            paths[key] = {"dist": None, "segs": []}
            continue
        full = trace(s, t, pre)
        pos = [i for i, v in enumerate(full) if v in VISIBLE]
        segs = []
        for a, b in zip(pos, pos[1:]):
            w = sum(edge_w(full[j], full[j + 1]) for j in range(a, b))
            segs.append({"from": NAME[full[a]], "to": NAME[full[b]],
                         "fromCode": full[a], "toCode": full[b],
                         "w": round(w, 1)})
        paths[key] = {"dist": round(dist[t], 1), "segs": segs}

# 画线用的连线（两端坐标距离 > 1 的边，避免室内重叠线）
links = []
seen = set()
for a, b, w in edges:
    if a in COORD and b in COORD:
        ax, ay = COORD[a]
        bx, by = COORD[b]
        if math.hypot(ax - bx, ay - by) > 1:
            k = tuple(sorted((a, b)))
            if k in seen:
                continue
            seen.add(k)
            links.append([a, b, round(w, 1)])

# 相邻地点的标签自动错开，避免「操场 / 体育馆」「38号楼 / 2食堂」等文字重叠
place_rows = []
placed = []
for c in places:
    x, y = nodes[c]["x"], nodes[c]["y"]
    near = sum(1 for (px, py) in placed if math.hypot(x - px, y - py) < 12)
    placed.append((x, y))
    place_rows.append({"code": c, "name": nodes[c]["name"], "mapNo": nodes[c]["mapNo"],
                       "x": x, "y": y, "kind": nodes[c]["kind"],
                       "labelDy": 26 + 16 * near})

data = {
    "places": place_rows,
    "roads": [{"code": c, "x": COORD[c][0], "y": COORD[c][1]} for c in roads],
    "links": links,
    "paths": paths,
    "coord": {c: list(v) for c, v in COORD.items()},
    "bounds": {"x": MAP_X, "y": MAP_Y},
}

tpl = r"""<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1.0">
<title>河海大学常州新校区 · 校园导航系统</title>
<style>
  * { box-sizing: border-box; margin: 0; padding: 0; }
  :root {
    --ink: #0f172a; --ink2: #475569; --line: #dbe4ee;
    --brand: #0c6fb4; --brand2: #1496d4; --accent: #f59e0b;
    --bg: #eef4fa; --card: #ffffff;
  }
  body {
    font-family: system-ui, -apple-system, "Segoe UI", "Microsoft YaHei", sans-serif;
    background: radial-gradient(1200px 600px at 15% -10%, #dceafa 0%, var(--bg) 55%) no-repeat, var(--bg);
    color: var(--ink); min-height: 100vh; padding: 26px 20px 40px;
  }
  .wrap { max-width: 1360px; margin: 0 auto; }
  header.top {
    background: linear-gradient(120deg, #0b5f9e 0%, #1487c9 55%, #35b3dd 100%);
    color: #fff; border-radius: 18px; padding: 20px 28px;
    display: flex; align-items: center; justify-content: space-between; gap: 18px;
    box-shadow: 0 14px 34px rgba(12,111,180,.28); flex-wrap: wrap;
  }
  header.top h1 { font-size: 21px; font-weight: 700; letter-spacing: .3px; }
  header.top p { font-size: 12.5px; opacity: .88; margin-top: 6px; }
  .stats { display: flex; gap: 22px; }
  .stat b { display: block; font-size: 19px; font-weight: 700; }
  .stat span { font-size: 11.5px; opacity: .8; }
  main { display: grid; grid-template-columns: minmax(0,1fr) 380px; gap: 20px; margin-top: 20px; }
  .card { background: var(--card); border-radius: 18px; box-shadow: 0 6px 22px rgba(23,54,86,.09); }
  .map-card { padding: 12px 12px 6px; position: relative; overflow: hidden; }
  .map-card::after {
    content: "拓扑示意图 · 非地理底图"; position: absolute; right: 18px; top: 16px;
    font-size: 11px; color: #93a7bb; letter-spacing: .5px;
  }
  svg#map { width: 100%; height: auto; display: block; }
  .panel { display: flex; flex-direction: column; gap: 16px; }
  .panel-box { padding: 18px; }
  .field { margin-bottom: 12px; }
  .field label { font-size: 12px; color: var(--ink2); font-weight: 600; letter-spacing: .3px; }
  .field select {
    width: 100%; margin-top: 6px; padding: 10px 12px; font-size: 14px; color: var(--ink);
    border: 1.5px solid var(--line); border-radius: 10px; background: #f8fbfe; outline: none;
    transition: .18s; font-family: inherit;
  }
  .field select:focus { border-color: var(--brand2); box-shadow: 0 0 0 3px rgba(20,150,212,.13); background: #fff; }
  .row { display: flex; gap: 10px; }
  .btn {
    flex: 1; padding: 11px 12px; border: none; border-radius: 10px; cursor: pointer;
    font-size: 14px; font-weight: 700; font-family: inherit; transition: .18s;
  }
  .btn.primary { background: linear-gradient(120deg,#0c6fb4,#1496d4); color: #fff; box-shadow: 0 6px 16px rgba(12,111,180,.3); }
  .btn.primary:hover { transform: translateY(-1px); box-shadow: 0 9px 20px rgba(12,111,180,.36); }
  .btn.ghost { background: #eef6fc; color: var(--brand); border: 1.5px solid #cfe5f6; flex: 0 0 54px; font-size: 16px; }
  .btn.ghost:hover { background: #e2f0fb; }
  .hint { font-size: 11.5px; color: #7d93a8; margin-top: 10px; line-height: 1.6; }
  #result { padding: 0 18px 18px; }
  .res-head { display: flex; align-items: baseline; gap: 8px; padding-top: 4px; }
  .res-head .num { font-size: 34px; font-weight: 800; color: var(--brand); letter-spacing: -1px; }
  .res-head .unit { font-size: 15px; color: var(--ink2); font-weight: 600; }
  .res-sub { font-size: 12.5px; color: var(--ink2); margin: 4px 0 14px; }
  .res-sub b { color: var(--accent); }
  ol.segs { list-style: none; display: flex; flex-direction: column; gap: 2px; }
  ol.segs li {
    display: grid; grid-template-columns: 22px 1fr auto; gap: 8px; align-items: center;
    font-size: 12.5px; padding: 8px 6px; border-radius: 8px; color: #33475c;
  }
  ol.segs li:nth-child(odd) { background: #f7fafd; }
  ol.segs .idx {
    width: 20px; height: 20px; border-radius: 50%; background: #e3f1fb; color: var(--brand);
    font-size: 11px; font-weight: 700; display: grid; place-items: center;
  }
  ol.segs .w { font-variant-numeric: tabular-nums; color: var(--brand); font-weight: 700; }
  .empty { padding: 26px 0; text-align: center; color: #9aacbe; font-size: 13px; }
  .fade { animation: fade .35s ease; }
  @keyframes fade { from { opacity: 0; transform: translateY(6px); } to { opacity: 1; transform: none; } }
  .legend { display: flex; flex-wrap: wrap; gap: 14px; padding: 12px 18px 16px; font-size: 12px; color: var(--ink2); }
  .lg { display: flex; align-items: center; gap: 6px; }
  .dot { width: 11px; height: 11px; border-radius: 50%; }
  @media (max-width: 1040px) { main { grid-template-columns: 1fr; } }
</style>
</head>
<body>
<div class="wrap">
  <header class="top">
    <div>
      <h1>河海大学常州新校区 · 校园导航系统</h1>
      <p>数据结构课程设计 · 邻接表 + 哈希索引 + 手写最小堆 + Dijkstra 最短路径 · 依据校方《楼栋信息一览表》</p>
    </div>
    <div class="stats">
      <div class="stat"><b id="s-place">0</b><span>可选地点</span></div>
      <div class="stat"><b id="s-road">0</b><span>道路路口</span></div>
      <div class="stat"><b id="s-edge">0</b><span>室外路段</span></div>
    </div>
  </header>

  <main>
    <section class="card map-card">
      <svg id="map" viewBox="0 0 1000 664" preserveAspectRatio="xMidYMid meet"></svg>
      <div class="legend">
        <div class="lg"><span class="dot" style="background:#f59e0b"></span>宿舍区</div>
        <div class="lg"><span class="dot" style="background:#0c6fb4"></span>教学区（02 公共教学楼）</div>
        <div class="lg"><span class="dot" style="background:#14a37f"></span>校园地点</div>
        <div class="lg"><span class="dot" style="background:#94a3b8;width:8px;height:8px"></span>道路路口</div>
        <div class="lg"><span class="dot" style="background:#0ea5e9;border-radius:2px;height:4px;width:18px"></span>最短路线</div>
        <div class="lg"><span class="dot" style="background:#bfe3f5"></span>西侧水系</div>
      </div>
      <div class="hint" style="padding:0 18px 14px">四至：上 北门(3号门) · 下 南门(1号门) · 右 东门(2号门) · 左 西门临校河；地点标签前缀为导览图编号。</div>
    </section>

    <aside class="panel">
      <div class="card panel-box">
        <div class="field">
          <label>起点</label>
          <select id="from"></select>
        </div>
        <div class="field">
          <label>终点</label>
          <select id="to"></select>
        </div>
        <div class="row">
          <button class="btn primary" id="go">查询最短路线</button>
          <button class="btn ghost" id="swap" title="交换起终点">⇅</button>
        </div>
        <div class="hint">提示：也可直接点击地图上的地点——第一次点击设起点，第二次点击设终点并自动查询。</div>
      </div>
      <div class="card" id="result">
        <div class="empty">请选择起点与终点后查询</div>
      </div>
    </aside>
  </main>
</div>

<script>
const DATA = __DATA__;
const SVGNS = "http://www.w3.org/2000/svg";
// 与 C++ 版同一坐标域、同一比例系数：x/y 等比，不产生拉伸
const S = 8.4;
const PX = x => 80 + x * S;
const PY = y => 80 + y * S;
const svg = document.getElementById("map");

function el(tag, attrs) {
  const e = document.createElementNS(SVGNS, tag);
  for (const k in attrs) e.setAttribute(k, attrs[k]);
  return e;
}

// 画布背景网格（0~100 x 0~60）
const grid = el("g", { opacity: ".5" });
for (let i = 0; i <= 10; i++) {
  grid.appendChild(el("line", { x1: PX(i*10), y1: PY(0), x2: PX(i*10), y2: PY(60), stroke: "#eaf1f8", "stroke-width": 1 }));
}
for (let j = 0; j <= 6; j++) {
  grid.appendChild(el("line", { x1: PX(0), y1: PY(j*10), x2: PX(100), y2: PY(j*10), stroke: "#eaf1f8", "stroke-width": 1 }));
}
svg.appendChild(grid);

// 校区边界 + 四至 + 西侧水系（与 ASCII 示意图一致）
const gB = el("g", {});
gB.appendChild(el("rect", { x: PX(0), y: PY(0), width: PX(100)-PX(0), height: PY(60)-PY(0),
  fill: "#f7fcff", stroke: "#bcd8ee", "stroke-width": 2, rx: 10 }));
gB.appendChild(el("rect", { x: 52, y: 92, width: 22, height: 480, fill: "#bfe3f5", opacity: ".7", rx: 11 }));
const wtext = el("text", { x: 34, y: 332, "text-anchor": "middle", "font-size": 12,
  fill: "#5b94b8", transform: "rotate(-90 34 332)" });
wtext.textContent = "西侧水系";
gB.appendChild(wtext);
function gate(x, y, label, anchor) {
  gB.appendChild(el("circle", { cx: x, cy: y, r: 5, fill: "#e2554e" }));
  const t = el("text", { x: x, y: y - 12, "text-anchor": anchor, "font-size": 12.5,
    fill: "#a03b36", "font-weight": 700 });
  t.textContent = label;
  gB.appendChild(t);
}
gate(PX(50), PY(0),  "北门(3号门)", "middle");
gate(PX(50), PY(60), "南门(1号门)", "middle");
gate(PX(100), PY(30), "东门(2号门)", "end");
gate(PX(0),  PY(30), "西门", "end");
svg.appendChild(gB);

// 画道路
const gRoad = el("g", {});
DATA.links.forEach(([a, b]) => {
  const p = DATA.coord[a], q = DATA.coord[b];
  if (!p || !q) return;
  gRoad.appendChild(el("line", {
    x1: PX(p[0]), y1: PY(p[1]), x2: PX(q[0]), y2: PY(q[1]),
    stroke: "#cfe0ef", "stroke-width": 3.2, "stroke-linecap": "round"
  }));
});
svg.appendChild(gRoad);

// 画路口
const gRoadPt = el("g", {});
DATA.roads.forEach(r => {
  gRoadPt.appendChild(el("circle", { cx: PX(r.x), cy: PY(r.y), r: 3.6, fill: "#94a3b8" }));
});
svg.appendChild(gRoadPt);

// 画路径层（在节点下方）
const gPath = el("g", {});
svg.appendChild(gPath);

// 画地点（kind 与 C++ VKind 数值对应：0 地点 / 2 宿舍门 / 4 教学楼门厅）
const KIND_COLOR = { 0: "#14a37f", 2: "#f59e0b", 4: "#0c6fb4" };
const gPlace = el("g", {});
DATA.places.forEach(p => {
  const g = el("g", { style: "cursor:pointer" });
  const cx = PX(p.x), cy = PY(p.y);
  const color = KIND_COLOR[p.kind] || "#14a37f";
  g.appendChild(el("circle", { cx, cy, r: 15, fill: color, opacity: ".13" }));
  g.appendChild(el("circle", { cx, cy, r: 7.5, fill: color, stroke: "#fff", "stroke-width": 2.5 }));
  const t = el("text", {
    x: cx, y: cy + (p.labelDy || 26), "text-anchor": "middle", "font-size": 13,
    "font-family": 'system-ui,"Microsoft YaHei",sans-serif',
    fill: "#22384d", "font-weight": 600
  });
  t.textContent = (p.mapNo ? p.mapNo + " " : "") + p.name;
  g.appendChild(t);
  g.addEventListener("click", () => onPick(p.code));
  gPlace.appendChild(g);
});
svg.appendChild(gPlace);

// 下拉框
const selFrom = document.getElementById("from"), selTo = document.getElementById("to");
DATA.places.forEach(p => {
  const label = (p.mapNo ? p.mapNo + " " : "") + p.name;
  selFrom.appendChild(new Option(label, p.code));
  selTo.appendChild(new Option(label, p.code));
});
selFrom.value = "D38-GATE";
selTo.value = "LIB";
document.getElementById("s-place").textContent = DATA.places.length;
document.getElementById("s-road").textContent = DATA.roads.length;
document.getElementById("s-edge").textContent = DATA.links.length;

let pickStage = 0;
function onPick(code) {
  if (pickStage === 0) { selFrom.value = code; pickStage = 1; }
  else { selTo.value = code; pickStage = 0; run(); }
}

document.getElementById("go").addEventListener("click", run);
document.getElementById("swap").addEventListener("click", () => {
  const a = selFrom.value; selFrom.value = selTo.value; selTo.value = a; run();
});

function run() {
  const s = selFrom.value, t = selTo.value;
  const p = DATA.paths[s + "|" + t];
  gPath.innerHTML = "";
  if (!p || p.dist === null) {
    document.getElementById("result").innerHTML = '<div class="empty">两点之间暂无可达路径</div>';
    return;
  }
  if (s === t) {
    document.getElementById("result").innerHTML = '<div class="empty">起点与终点相同，距离为 0</div>';
    return;
  }
  // 高亮折线：用分段端点的内部编码直接查坐标（不再按中文名反查）
  const pts = [];
  p.segs.forEach((sg, i) => {
    if (i === 0 && DATA.coord[sg.fromCode]) pts.push(DATA.coord[sg.fromCode]);
    if (DATA.coord[sg.toCode]) pts.push(DATA.coord[sg.toCode]);
  });
  if (pts.length >= 2) {
    const pl = el("polyline", {
      points: pts.map(c => PX(c[0]) + "," + PY(c[1])).join(" "),
      fill: "none", stroke: "#0ea5e9", "stroke-width": 6.5,
      "stroke-linecap": "round", "stroke-linejoin": "round", opacity: ".92"
    });
    gPath.appendChild(pl);
    const len = (pl.getTotalLength ? pl.getTotalLength() : 0) || 0;
    if (len > 1) {
      pl.setAttribute("stroke-dasharray", len);
      pl.setAttribute("stroke-dashoffset", len);
      pl.style.transition = "stroke-dashoffset .7s ease";
      requestAnimationFrame(() => pl.setAttribute("stroke-dashoffset", 0));
    }
  }
  const mins = Math.floor(p.dist / 1.3 / 60), secs = Math.floor(p.dist / 1.3) % 60;
  let html = '<div class="res-head fade"><span class="num">' + p.dist.toFixed(1) +
    '</span><span class="unit">米</span></div>' +
    '<div class="res-sub">步行约 <b>' + mins + " 分 " + secs + " 秒</b> · 共 " + p.segs.length + ' 段</div>' +
    '<ol class="segs fade">';
  p.segs.forEach((sg, i) => {
    html += '<li><span class="idx">' + (i + 1) + '</span><span>' + sg.from + " → " + sg.to +
      '</span><span class="w">' + sg.w.toFixed(1) + '</span></li>';
  });
  html += "</ol>";
  document.getElementById("result").innerHTML = html;
}

run();
</script>
</body>
</html>
"""

html = tpl.replace("__DATA__", json.dumps(data, ensure_ascii=False, separators=(",", ":")))
out = os.path.join(BASE, "campus_map.html")
with open(out, "w", encoding="utf-8", newline="\n") as f:
    f.write(html)

print("D38-GATE->LIB :", paths["D38-GATE|LIB"]["dist"])
print("D38-GATE->A-H :", paths["D38-GATE|A-H"]["dist"])
print("LIB->FIELD    :", paths["LIB|FIELD"]["dist"])
print("GYM->D38-GATE :", paths.get("GYM|D38-GATE", {}).get("dist"))
print("places=%d roads=%d links=%d paths=%d html=%d bytes" %
      (len(places), len(roads), len(links), len(paths), len(html)))

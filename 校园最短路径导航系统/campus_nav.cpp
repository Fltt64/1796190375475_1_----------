/* ============================================================================
 * 课题：河海大学常州新校区（长荡湖校区）· 校园导航系统
 *       数据结构课程设计 · 选题十三  —— 校核版 v2.1（依据校方《楼栋信息一览表》重排地图）
 * 参考教材：严蔚敏《数据结构（C 语言版）》第 7 章 图
 * 核心算法：邻接表 + 手写可扩容二叉最小堆 + Dijkstra 单源最短路径
 *           + 手写哈希索引（顶点名 -> 下标，均摊 O(1)）
 *
 * 编译： g++ -std=c++11 campus_nav.cpp -o campus_nav.exe
 *        （或 cl /EHsc campus_nav.cpp）
 * 运行： ./campus_nav.exe               交互式查询
 *       ./campus_nav.exe --selftest    内置正确性自检（两版对拍 / 松弛不等式 /
 *                                      路径回溯 / 不可达边界）
 * 扩展： 同目录 map_data.txt 可新增地点与道路、覆盖边权；格式见 buildMapFileHelp()
 *
 * 设计要点（保留并强化原设计）：
 *   1) 电梯 / 楼梯被建模为「同一竖井在不同楼层的顶点副本 + 层间带权边」，
 *      因此「一楼出楼不乘梯」「高楼层优先乘梯」等分支由图拓扑自然给出，
 *      流程中没有任何 if-else 特判 —— 这是本设计最主要的建模思想。
 *   2) 每座教学楼 4 个一楼入口都是普通顶点，Dijkstra 自动挑选最省脚力的门。
 *   3) 一次 Dijkstra 求出到全部顶点的最短距离，多目标复用、按语义分段回溯。
 *   4) 除 iostream / string 外，图、哈希、堆、路径回溯全部自己编写，
 *      符合指导书「除栈与队列可用现成模板，其它都自己编写」的要求。
 *
 * 说明：本系统的「地图」是图论拓扑示意图，坐标为教学用抽象网格坐标，
 *       不含真实经纬度、不加载任何地理底图瓦片、不绘制行政区划边界。
 * ============================================================================ */
#define _CRT_SECURE_NO_WARNINGS
#include <iostream>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <cctype>
#include <cmath>
#include <ctime>
#include <string>
#ifdef _WIN32
#include <windows.h>
#endif
using namespace std;

/* ---------------------------- 一、常量与规模 ---------------------------- */
const int    MAXV      = 4096;          // 最大顶点数（v1.0 为 1000，此处放宽以支持扩展）
const int    MAXE      = 20000;         // 最大无向边条数（邻接表存 2*MAXE 个表项）
const int    NAME_LEN  = 40;            // 中文显示名最大字节数
const int    CODE_LEN  = 24;            // 内部编码最大长度
const int    HASH_SIZE = 8192;          // 哈希桶数（2 的幂）
const double INF       = 1e18;
const double WALK_SPD  = 1.3;           // 折算步行速度 1.3 m/s
const double GRID_M    = 8.0;           // 1 个示意网格单位折算 8 米（校核：宿舍区->教学区约 400~500 m）
const double ROAD_K    = 1.60 * GRID_M; // 室外道路绕行系数
const double LINK_K    = 1.30 * GRID_M; // 建筑接入步道系数
const double EPS       = 1e-9;

/* 示意网格范围：x 向东 0~100，y 向南 0~60，与导览图主体长宽比一致。
   北门(3号门) 在上边界中点、南门(1号门) 在下边界中点，
   东门(2号门) 在右边界、西门临西侧水系（校河）。
   ASCII 示意图与 HTML 页面共用此坐标域与同一比例系数，避免换算失真。 */
const double MAP_X = 100.0, MAP_Y = 60.0;
static const char BLD[4] = { 'A', 'B', 'C', 'D' };  // 公共教学楼(02) A/B/C/D 区
static const int  TEACH_N = 4;

const int DORM_F = 6, DORM_R = 6;       // 宿舍 6 层，每层 01~06（与 v1.0 注释一致）
const int TCH_F  = 5, TCH_R  = 6;       // 教学楼 5 层，每层 01~06 教室

/* 自拟等效距离（单位：米），依据见报告 4.3 节 */
const double W_ROOM_NEAR  = 12.0;       // 近端房间 <-> 本层走廊
const double W_ROOM_FAR   = 20.0;       // 远端房间 <-> 本层走廊
const double W_HALL_ELEV  = 10.0;       // 本层走廊 <-> 本层电梯口
const double W_HALL_STAIR = 12.0;       // 本层走廊 <-> 本层楼梯口
const double W_ELEV_FLOOR = 22.0;       // 电梯相邻层（层高 + 等待折算）
const double W_STAIR_FLOOR= 34.0;       // 楼梯相邻层（爬升 + 体力折算）
const double W_E1_GATE    = 18.0;       // 一楼电梯口 <-> 楼栋大门
const double W_C1_GATE    = 22.0;       // 一楼走廊   <-> 楼栋大门（不乘梯直连）

/* ------------------------- 二、数据结构定义 ------------------------- */
/* （1）顶点类别：用枚举显式记录语义，取代 v1.0 靠字符串前缀猜语义的做法。
        新增任意节点后，分段路线标签自动正确，无需改 stageName()。 */
enum VKind {
    K_POI = 0,      // 可选地点（图书馆、食堂、操场等）
    K_ROAD,         // 室外路口
    K_GATE,         // 楼栋大门
    K_ENTRANCE,     // 教学楼一楼入口
    K_HALL,         // 门厅
    K_CORRIDOR,     // 楼层走廊
    K_ROOM,         // 宿舍房间 / 教室
    K_ELEVATOR,     // 电梯口
    K_STAIR         // 楼梯口
};

struct Vertex {
    char   code[CODE_LEN];      // 内部编码（唯一键）
    char   name[NAME_LEN];      // 中文显示名
    int    kind;                // VKind
    int    floor;               // 所在楼层（室外节点为 0）
    double x, y;                // 示意网格坐标 x:0~100（东）, y:0~60（南）
    bool   selectable;          // 是否出现在「地点一览」中
    char   mapNo[12];           // 校方《楼栋信息一览表》编号（01 / 38 / 42 ...）
};

/* （2）带权无向图的邻接表（教材 7.2 节，链式前向星写法）。
        v1.0 用 1000x1000 邻接矩阵（8 MB，且 O(n^2) 初始化与扫描）；
        校园图是稀疏图，邻接表把空间降到 O(n+m)，松弛只遍历真实出边。 */
struct EdgeNode {
    int    to;
    double w;
    int    next;
};

struct ALGraph {
    Vertex   vexs[MAXV];
    int      head[MAXV];
    EdgeNode edges[MAXE * 2];
    int      vexnum;            // 顶点数
    int      edgenum;           // 无向边条数
    int      ecnt;              // 已使用的边表项数
};
static ALGraph G;

/* （3）手写哈希索引：链地址法，把 findVex 从 O(n) 降到均摊 O(1)。
        注意：哈希相等只是候选，必须用 strcmp 二次确认，防碰撞误判。 */
struct HashNode { int idx; int next; };
struct NameIndex {
    int       bucket[HASH_SIZE];
    HashNode  nodes[MAXV];
    int       cnt;
    void init() {
        for (int i = 0; i < HASH_SIZE; ++i) bucket[i] = -1;
        cnt = 0;
    }
    unsigned int hash(const char* s) const {
        unsigned int h = 2166136261u;                 // FNV-1a
        while (*s) { h ^= (unsigned char)*s++; h *= 16777619u; }
        return h & (HASH_SIZE - 1);
    }
    void insert(const char* s, int idx) {
        if (cnt >= MAXV) return;
        unsigned int b = hash(s);
        nodes[cnt].idx = idx;  nodes[cnt].next = bucket[b];
        bucket[b] = cnt++;
    }
    int find(const char* s) const {
        for (int e = bucket[hash(s)]; e != -1; e = nodes[e].next)
            if (strcmp(G.vexs[nodes[e].idx].code, s) == 0) return nodes[e].idx;
        return -1;
    }
};
static NameIndex IDX;

/* （4）手写二叉最小堆：数组实现 + 惰性删除 + 动态扩容。
        v1.0 固定容量 MAXV*20，成功松弛次数上界其实是边数 m，
        扩展道路后存在越界写风险；此处按需要倍增扩容，彻底消除该隐患。 */
struct HeapNode { double key; int v; };
struct MinHeap {
    HeapNode* a;
    int sz, cap;
    MinHeap() : a(NULL), sz(0), cap(0) {}
    ~MinHeap() { if (a) delete[] a; }
    void reserve(int need) {
        if (need <= cap) return;
        int nc = cap ? cap : 1024;
        while (nc < need) nc *= 2;
        HeapNode* na = new HeapNode[nc];
        for (int i = 0; i < sz; ++i) na[i] = a[i];
        delete[] a;  a = na;  cap = nc;
    }
    bool empty() const { return sz == 0; }
    void push(double k, int v) {                    // 上浮 O(log n)
        reserve(sz + 1);
        int i = sz++;
        while (i > 0) {
            int p = (i - 1) / 2;
            if (a[p].key <= k) break;
            a[i] = a[p];  i = p;
        }
        a[i].key = k;  a[i].v = v;
    }
    bool pop(double& k, int& v) {                   // 下沉 O(log n)
        if (sz == 0) return false;
        k = a[0].key;  v = a[0].v;
        HeapNode x = a[--sz];
        if (sz > 0) {
            int i = 0;
            while (2 * i + 1 < sz) {
                int c = 2 * i + 1;
                if (c + 1 < sz && a[c + 1].key < a[c].key) ++c;
                if (a[c].key >= x.key) break;
                a[i] = a[c];  i = c;
            }
            a[i] = x;
        }
        return true;
    }
};

/* --------------------------- 三、图的基本操作 --------------------------- */
void initGraph() {
    G.vexnum = G.edgenum = G.ecnt = 0;
    for (int i = 0; i < MAXV; ++i) G.head[i] = -1;   // O(n)，不再是 O(n^2)
    IDX.init();
}

int findVex(const char* s) { return IDX.find(s); }

int addVex(const char* code, const char* name, int kind,
           double x, double y, bool selectable, int floor = 0,
           const char* mapNo = "") {
    int k = findVex(code);
    if (k >= 0) return k;
    if (G.vexnum >= MAXV) { cerr << "[错误] 顶点数超过 MAXV=" << MAXV << "\n"; return -1; }
    int i = G.vexnum++;
    snprintf(G.vexs[i].code, CODE_LEN, "%s", code);
    snprintf(G.vexs[i].name, NAME_LEN, "%s", name);
    G.vexs[i].kind = kind;
    G.vexs[i].floor = floor;
    G.vexs[i].x = x;  G.vexs[i].y = y;
    G.vexs[i].selectable = selectable;
    snprintf(G.vexs[i].mapNo, sizeof(G.vexs[i].mapNo), "%s", mapNo ? mapNo : "");
    G.head[i] = -1;
    IDX.insert(G.vexs[i].code, i);
    return i;
}

/* 取两点间边权；不存在返回 INF。用于路线明细的分段累加。 */
double edgeWeight(int u, int v) {
    for (int e = G.head[u]; e != -1; e = G.edges[e].next)
        if (G.edges[e].to == v) return G.edges[e].w;
    return INF;
}

/* 添加 / 覆盖一条无向带权边。Dijkstra 要求非负权，此处显式校验。
   cover=true 时用于 map_data.txt 覆盖已有边权（v1.0 只能跳过，无法更新）。 */
bool addEdge(const char* a, const char* b, double w, bool cover = false) {
    if (w < 0) { cerr << "[错误] 出现负权边 " << a << "-" << b << "\n"; return false; }
    int i = findVex(a), j = findVex(b);
    if (i < 0 || j < 0 || i == j) { cerr << "[错误] 边端点不存在 " << a << "-" << b << "\n"; return false; }
    for (int e = G.head[i]; e != -1; e = G.edges[e].next) {
        if (G.edges[e].to == j) {
            if (cover) {
                G.edges[e].w = w;
                for (int f = G.head[j]; f != -1; f = G.edges[f].next)
                    if (G.edges[f].to == i) { G.edges[f].w = w; break; }
            }
            return true;                                   // 已存在，不重复计数
        }
    }
    if (G.ecnt + 2 > MAXE * 2) { cerr << "[错误] 边数超过 MAXE=" << MAXE << "\n"; return false; }
    G.edges[G.ecnt].to = j; G.edges[G.ecnt].w = w; G.edges[G.ecnt].next = G.head[i]; G.head[i] = G.ecnt++;
    G.edges[G.ecnt].to = i; G.edges[G.ecnt].w = w; G.edges[G.ecnt].next = G.head[j]; G.head[j] = G.ecnt++;
    ++G.edgenum;
    return true;
}

/* 由示意坐标折算道路长度：避免手写大量魔数，新增道路自动获得合理权值。 */
double roadWeight(const char* a, const char* b, double k) {
    int i = findVex(a), j = findVex(b);
    if (i < 0 || j < 0) return 0.0;
    double dx = G.vexs[i].x - G.vexs[j].x, dy = G.vexs[i].y - G.vexs[j].y;
    double w = sqrt(dx * dx + dy * dy) * k;
    return w < 5.0 ? 5.0 : w;                              // 最小 5 m，避免出现零权边
}

/* --------------------------- 四、校园图构建 --------------------------- */
/* 布局依据：校方《楼栋信息一览表》与「内核外环、两轴穿玉带」总体规划——
   北门(3号门) 在上、南门(1号门) 在下、东门(2号门) 在右、西门临西侧水系；
   图书馆(01) 居中为「定海神针」，公共教学楼(02) 的 A/B/C/D 区环列其北、西侧；
   一食堂(19) 在西、二食堂(42) 在北、三食堂(54) 在东；
   11-18 / 36-41 / 45-53 为学生宿舍组团，38号宿舍楼属 36-41 组团；
   体育场(10，即本系统「操场」) 在西南，43 体育场在东北。
   坐标为 0~100 x 0~60 的教学示意网格，非真实地理坐标。 */
struct PlaceDef {
    const char* code; const char* name; const char* mapNo;
    double x, y; int kind;
};
static const PlaceDef PLACES[] = {
    {"D38-GATE", "38号宿舍楼", "38",  64,  8, K_GATE},   // 36-41 学生宿舍组团
    {"A-H",      "A教学楼",   "02A", 56, 20, K_HALL},   // 公共教学楼(02) A 区
    {"B-H",      "B教学楼",   "02B", 44, 20, K_HALL},
    {"C-H",      "C教学楼",   "02C", 38, 30, K_HALL},
    {"D-H",      "D教学楼",   "02D", 40, 38, K_HALL},
    {"LIB",      "图书馆",     "01", 50, 30, K_POI},    // 校园正中，南北轴交汇
    {"FIELD",    "操场",       "10", 16, 48, K_POI},    // 10 体育场（红色跑道）
    {"CANT1",    "1食堂",      "19", 18, 24, K_POI},    // 19 一食堂
    {"CANT2",    "2食堂",      "42", 72, 14, K_POI},    // 42 二食堂
    {"CANT3",    "3食堂",      "54", 84, 28, K_POI}     // 54 三食堂
};
static const int PLACE_N = (int)(sizeof(PLACES) / sizeof(PLACES[0]));

/* 路网 = 外环(8 路口) + 南北中轴 + 东西轴 + 内核环(4 路口)，对应「一环两轴」。 */
struct RoadPt { const char* code; double x, y; };
static const RoadPt ROADS[] = {
    {"P0",  50,  4}, {"P1",  78,  8}, {"P2",  94, 30}, {"P3",  78, 52},
    {"P4",  50, 56}, {"P5",  22, 52}, {"P6",   6, 30}, {"P7",  22,  8},
    {"P8",  50, 24}, {"P9",  50, 40}, {"P10", 36, 30}, {"P11", 66, 30}
};
static const int ROAD_N = (int)(sizeof(ROADS) / sizeof(ROADS[0]));

static const char* ROAD_LINKS[][2] = {
    /* 外环北路 -> 外环东路 -> 外环南路 -> 外环西路 */
    {"P0","P1"},{"P1","P2"},{"P2","P3"},{"P3","P4"},{"P4","P5"},
    {"P5","P6"},{"P6","P7"},{"P7","P0"},
    /* 南北中轴（北门 -> 图书馆 -> 南门） */
    {"P0","P8"},{"P8","P9"},{"P9","P4"},
    /* 东西轴（西门 -> 图书馆 -> 东门） */
    {"P6","P10"},{"P10","P11"},{"P11","P2"},
    /* 内核环路（围绕中央图书馆与水系） */
    {"P8","P11"},{"P11","P9"},{"P9","P10"},{"P10","P8"},
    /* 组团联络 */
    {"P7","P8"},{"P1","P11"},{"P3","P9"},{"P5","P10"}
};
static const int LINK_N = (int)(sizeof(ROAD_LINKS) / sizeof(ROAD_LINKS[0]));

/* 仅由「代表点」直接接入路网的建筑（教学楼走 4 入口，见 buildTeaching）。 */
static const char* PLACE_LINKS[][2] = {
    {"D38-GATE","P1"}, {"D38-GATE","P0"},
    {"LIB","P8"}, {"LIB","P9"}, {"LIB","P10"}, {"LIB","P11"},
    {"FIELD","P5"}, {"FIELD","P6"},
    {"CANT1","P6"}, {"CANT1","P7"},
    {"CANT2","P1"}, {"CANT2","P11"},
    {"CANT3","P2"}, {"CANT3","P11"}
};
static const int PLINK_N = (int)(sizeof(PLACE_LINKS) / sizeof(PLACE_LINKS[0]));

void buildOutdoor() {
    char nm[NAME_LEN];
    for (int i = 0; i < ROAD_N; ++i) {
        snprintf(nm, NAME_LEN, "校园路口 %s", ROADS[i].code);
        addVex(ROADS[i].code, nm, K_ROAD, ROADS[i].x, ROADS[i].y, false);
    }
    for (int i = 0; i < PLACE_N; ++i)
        addVex(PLACES[i].code, PLACES[i].name, PLACES[i].kind,
               PLACES[i].x, PLACES[i].y, true, 0, PLACES[i].mapNo);
    for (int i = 0; i < LINK_N; ++i)
        addEdge(ROAD_LINKS[i][0], ROAD_LINKS[i][1],
                roadWeight(ROAD_LINKS[i][0], ROAD_LINKS[i][1], ROAD_K));
    for (int i = 0; i < PLINK_N; ++i)
        addEdge(PLACE_LINKS[i][0], PLACE_LINKS[i][1],
                roadWeight(PLACE_LINKS[i][0], PLACE_LINKS[i][1], LINK_K));
}

/* 宿舍楼内部：6 层 x（房间 / 走廊 / 电梯口 / 楼梯口）。
   一楼同时有「走廊直连大门」与「电梯口连大门」，前者更短，
   故一楼出发不会被选中电梯边 —— 这就是「一楼不乘电梯」的自动实现。 */
void buildDorm() {
    char a[CODE_LEN], b[CODE_LEN], na[NAME_LEN], nb[NAME_LEN];
    const double X = 64, Y = 8;      // 与 38号宿舍楼(36-41 组团) 的示意坐标一致
    for (int f = 1; f <= DORM_F; ++f) {
        snprintf(a, CODE_LEN, "D38-%d-C", f);
        snprintf(na, NAME_LEN, "38号楼%d层走廊", f);
        addVex(a, na, K_CORRIDOR, X, Y, false, f);
        for (int r = 1; r <= DORM_R; ++r) {
            snprintf(b, CODE_LEN, "D38-%d-R%02d", f, r);
            snprintf(nb, NAME_LEN, "38号楼%d层%02d室", f, r);
            addVex(b, nb, K_ROOM, X, Y, false, f);
            addEdge(a, b, r <= 3 ? W_ROOM_NEAR : W_ROOM_FAR);
        }
        snprintf(b, CODE_LEN, "D38-%d-E", f);
        snprintf(nb, NAME_LEN, "38号楼电梯口%dF", f);
        addVex(b, nb, K_ELEVATOR, X, Y, false, f);
        addEdge(a, b, W_HALL_ELEV);
        snprintf(b, CODE_LEN, "D38-%d-S", f);
        snprintf(nb, NAME_LEN, "38号楼楼梯口%dF", f);
        addVex(b, nb, K_STAIR, X, Y, false, f);
        addEdge(a, b, W_HALL_STAIR);
        if (f > 1) {
            snprintf(a, CODE_LEN, "D38-%d-E", f); snprintf(b, CODE_LEN, "D38-%d-E", f - 1);
            addEdge(a, b, W_ELEV_FLOOR);                  // 电梯竖井层间边
            snprintf(a, CODE_LEN, "D38-%d-S", f); snprintf(b, CODE_LEN, "D38-%d-S", f - 1);
            addEdge(a, b, W_STAIR_FLOOR);                 // 楼梯：备选垂直通道
        }
    }
    addEdge("D38-1-C", "D38-GATE", W_C1_GATE);
    addEdge("D38-1-E", "D38-GATE", W_E1_GATE);
}

/* A / B / C / D 四座教学楼：每座 4 个一楼入口（东/西/南/北）分别接入
   距离最近的 4 个路口，Dijkstra 自动挑选总代价最小的门 —— 无 if-else 特判。 */
void buildTeaching() {
    static const char* DIR_CODE[4] = { "E", "W", "S", "N" };
    static const char* DIR_NAME[4] = { "东门", "西门", "南门", "北门" };
    static const double OFF[4][2] = { {3,0}, {-3,0}, {0,3}, {0,-3} };
    static const double ENT_HALL_W[4] = { 16, 18, 14, 20 };
    char a[CODE_LEN], b[CODE_LEN], na[NAME_LEN], nb[NAME_LEN];

    for (int k = 0; k < TEACH_N; ++k) {
        char X = BLD[k];
        char hall[CODE_LEN]; snprintf(hall, CODE_LEN, "%c-H", X);
        int hv = findVex(hall);
        double bx = G.vexs[hv].x, by = G.vexs[hv].y;   // 按编码取坐标，不依赖 PLACES 顺序

        /* 选出离本楼最近的 4 个路口（简单选择，n=10） */
        int cand[4]; bool used[ROAD_N] = { false };
        for (int e = 0; e < 4; ++e) {
            int pick = 0; double bd = 1e18;
            for (int r = 0; r < ROAD_N; ++r) {
                if (used[r]) continue;
                double dx = bx - ROADS[r].x, dy = by - ROADS[r].y;
                double d = dx * dx + dy * dy;
                if (d < bd) { bd = d; pick = r; }
            }
            cand[e] = pick; used[pick] = true;
        }
        snprintf(a, CODE_LEN, "%c-H", X);
        for (int e = 0; e < 4; ++e) {
            snprintf(b, CODE_LEN, "%c-%s", X, DIR_CODE[e]);
            snprintf(nb, NAME_LEN, "%c教学楼%s", X, DIR_NAME[e]);
            addVex(b, nb, K_ENTRANCE, bx + OFF[e][0], by + OFF[e][1], false);
            addEdge(b, ROADS[cand[e]].code, roadWeight(b, ROADS[cand[e]].code, LINK_K));
            addEdge(b, a, ENT_HALL_W[e]);                  // 入口 -> 门厅
        }
        /* 门厅同时连一楼电梯口与一楼走廊（一楼教室可直达，不必乘梯）。
           addEdge 要求端点已存在，故先登记这两个一楼顶点；
           下面的楼层循环 f=1 时 addVex 幂等返回，名字保持一致。 */
        snprintf(b, CODE_LEN, "%c-1-E", X); snprintf(nb, NAME_LEN, "%c教学楼电梯口1F", X);
        addVex(b, nb, K_ELEVATOR, bx, by, false, 1);
        snprintf(b, CODE_LEN, "%c-1-C", X); snprintf(nb, NAME_LEN, "%c教学楼1层走廊", X);
        addVex(b, nb, K_CORRIDOR, bx, by, false, 1);
        snprintf(a, CODE_LEN, "%c-H", X);
        snprintf(b, CODE_LEN, "%c-1-E", X); addEdge(a, b, 10.0);
        snprintf(b, CODE_LEN, "%c-1-C", X); addEdge(a, b, 14.0);

        for (int f = 1; f <= TCH_F; ++f) {
            snprintf(a, CODE_LEN, "%c-%d-E", X, f);
            snprintf(na, NAME_LEN, "%c教学楼电梯口%dF", X, f);
            addVex(a, na, K_ELEVATOR, bx, by, false, f);
            snprintf(b, CODE_LEN, "%c-%d-C", X, f);
            snprintf(nb, NAME_LEN, "%c教学楼%d层走廊", X, f);
            addVex(b, nb, K_CORRIDOR, bx, by, false, f);
            addEdge(a, b, 8.0);
            for (int r = 1; r <= TCH_R; ++r) {
                char c[CODE_LEN], nc[NAME_LEN];
                snprintf(c, CODE_LEN, "%c-%d-R%02d", X, f, r);
                snprintf(nc, NAME_LEN, "%c教学楼%d层%02d教室", X, f, r);
                addVex(c, nc, K_ROOM, bx, by, false, f);
                addEdge(b, c, 12.0 + 4.0 * (r - 1));
            }
            if (f > 1) {
                snprintf(a, CODE_LEN, "%c-%d-E", X, f);
                snprintf(b, CODE_LEN, "%c-%d-E", X, f - 1);
                addEdge(a, b, W_ELEV_FLOOR);               // 上行电梯层间边
            }
        }
    }
}

void buildCampus() {
    buildOutdoor();
    buildDorm();
    buildTeaching();
}

/* --------------------- 五、文件扩展：节点与道路 --------------------- */
/* map_data.txt 格式（# 开头为注释）：
 *   NODE <编码> <中文名> <x> <y>            新增一个可选地点
 *   EDGE <编码A> <编码B> <权值米>          新增或覆盖一条道路/连廊
 *   <编码A> <编码B> <权值米>               兼容 v1.0 的三列旧格式
 * 例：
 *   NODE GYM 体育馆 64 52
 *   EDGE GYM P6 90
 *   P0 P3 210
 */
void loadMapFile(const char* file) {
    ifstream fin(file);
    if (!fin) { cout << "  (未找到 " << file << "，使用内置默认校园图)\n"; return; }
    string tok, sa, sb;  double w, x, y;
    int nNode = 0, nEdge = 0;
    while (fin >> tok) {
        if (tok[0] == '#') { getline(fin, sa); continue; }
        if (tok == "NODE") {
            if (!(fin >> sa >> sb >> x >> y)) break;
            string rest, tag;
            getline(fin, rest);                 // 吃掉本行剩余字段，兼容 --export 的 NODE 行
            size_t p = rest.find_first_not_of(" \t");
            if (p != string::npos) {
                size_t q = rest.find_first_of(" \t", p);
                tag = rest.substr(p, q == string::npos ? string::npos : q - p);
            }
            if (addVex(sa.c_str(), sb.c_str(), K_POI, x, y, true, 0,
                       tag.c_str()) >= 0) ++nNode;
        } else if (tok == "EDGE") {
            if (!(fin >> sa >> sb >> w)) break;
            if (w >= 0 && addEdge(sa.c_str(), sb.c_str(), w, true)) ++nEdge;
        } else {
            sa = tok;
            if (!(fin >> sb >> w)) break;
            if (w >= 0 && addEdge(sa.c_str(), sb.c_str(), w, true)) ++nEdge;
        }
    }
    cout << "  (已从 " << file << " 扩展 " << nNode << " 个地点 / " << nEdge << " 条道路)\n";
}

/* 把当前路网导出为可再次读入的文件，便于保存扩展结果（课程设计文件操作要求）。 */
/* 把当前路网导出为可再次读入的文件（课程设计文件操作要求）。
   新增 NODE 行携带坐标 / 图上编号 / 类别 / 可选标志，
   使 gen_map.py 生成的 HTML 页面与本程序共用同一份节点与路线数据，不再双份硬编码。
   名称中的空格临时替换为 '_'（如「校园路口 P0」），保证按空格分列可解析。 */
void saveMapFile(const char* file) {
    ofstream fout(file);
    if (!fout) { cout << "  [错误] 无法写入 " << file << "\n"; return; }
    fout << "# 河海大学常州新校区 校园导航系统 · 路网数据\n";
    fout << "# NODE <编码> <名称> <x> <y> <图上编号> <类别> <可选>\n";
    fout << "# EDGE <编码A> <编码B> <权值米>\n";
    fout << fixed << setprecision(1);
    for (int u = 0; u < G.vexnum; ++u) {
        string nm = G.vexs[u].name;
        for (size_t i = 0; i < nm.size(); ++i) if (nm[i] == ' ') nm[i] = '_';
        fout << "NODE " << G.vexs[u].code << " " << nm << " "
             << G.vexs[u].x << " " << G.vexs[u].y << " "
             << (G.vexs[u].mapNo[0] ? G.vexs[u].mapNo : "-") << " "
             << G.vexs[u].kind << " " << (G.vexs[u].selectable ? 1 : 0) << "\n";
    }
    for (int u = 0; u < G.vexnum; ++u)
        for (int e = G.head[u]; e != -1; e = G.edges[e].next)
            if (u < G.edges[e].to)
                fout << "EDGE " << G.vexs[u].code << " " << G.vexs[G.edges[e].to].code
                     << " " << G.edges[e].w << "\n";
    cout << "  (已导出 " << G.vexnum << " 个顶点 / " << G.edgenum << " 条边到 " << file << ")\n";
}

/* ---------------------- 六、核心算法：Dijkstra ---------------------- */
/* 正确性依据（非负权）：每轮取未确定集合中 dist 最小的 u。若存在更短路 P 到 u，
   设 v 是 P 上第一个未确定顶点，则 dist[v] <= len(P) < dist[u]，与 u 最小矛盾。
   故 dist[u] 已定型；对其出边松弛保持「dist 为已确定集合可达的最短上界」不变式。 */

/* 版本 A：教材标准版，选最小 O(n) 扫全体 -> O(n^2 + m)，用于教学对照。 */
void dijkstraBasic(int s, double dist[], int pre[]) {
    static bool done[MAXV];
    for (int i = 0; i < G.vexnum; ++i) { dist[i] = INF; pre[i] = -1; done[i] = false; }
    dist[s] = 0.0;
    for (int k = 0; k < G.vexnum; ++k) {
        int u = -1; double best = INF;
        for (int i = 0; i < G.vexnum; ++i)
            if (!done[i] && dist[i] < best) { best = dist[i]; u = i; }
        if (u < 0) break;                                  // 剩余顶点均不可达
        done[u] = true;
        for (int e = G.head[u]; e != -1; e = G.edges[e].next) {
            int v = G.edges[e].to; double w = G.edges[e].w;
            if (!done[v] && dist[v] > best + w + EPS) { dist[v] = best + w; pre[v] = u; }
        }
    }
}

/* 版本 B：邻接表 + 手写最小堆（惰性删除）。
   复杂度 O((n + m) log m)，空间 O(n + m) —— v1.0 邻接矩阵下堆优化并不能
   降低 O(n^2) 扫描，改用邻接表后优化才真正生效。 */
void dijkstraHeap(int s, double dist[], int pre[]) {
    static bool done[MAXV];
    for (int i = 0; i < G.vexnum; ++i) { dist[i] = INF; pre[i] = -1; done[i] = false; }
    dist[s] = 0.0;
    MinHeap hp;
    hp.push(0.0, s);
    while (!hp.empty()) {
        double d; int u;
        hp.pop(d, u);
        if (done[u]) continue;                             // 过期记录
        if (d > dist[u] + EPS) continue;                   // 双保险：非当前最优值
        done[u] = true;
        for (int e = G.head[u]; e != -1; e = G.edges[e].next) {
            int v = G.edges[e].to; double w = G.edges[e].w;
            if (!done[v] && dist[v] > d + w + EPS) {
                dist[v] = d + w; pre[v] = u; hp.push(dist[v], v);
            }
        }
    }
}

/* 由 pre[] 回溯 s -> t 的顶点序列，返回长度；不可达返回 0。 */
int getPath(int s, int t, const int pre[], int path[]) {
    int len = 0, cur = t;
    if (s < 0 || t < 0 || (s != t && pre[t] < 0)) return 0;
    while (cur >= 0 && len < MAXV) {
        path[len++] = cur;
        if (cur == s) break;
        cur = pre[cur];
    }
    if (len == 0 || path[len - 1] != s) return 0;
    for (int i = 0; i < len / 2; ++i) {
        int tmp = path[i]; path[i] = path[len - 1 - i]; path[len - 1 - i] = tmp;
    }
    return len;
}

/* ------------------- 七、输出：语义分段与界面 ------------------- */
/* 分段标签完全由顶点类别驱动，新增节点无需修改本函数。 */
const char* stageName(int u, int v) {
    const Vertex& A = G.vexs[u]; const Vertex& B = G.vexs[v];
    if (A.kind == K_ELEVATOR && B.kind == K_ELEVATOR && A.floor != B.floor)
        return B.floor > A.floor ? "乘电梯上行" : "乘电梯下行";
    if (A.kind == K_STAIR && B.kind == K_STAIR && A.floor != B.floor)
        return B.floor > A.floor ? "走楼梯上行" : "走楼梯下行";
    if (A.kind == K_ROAD || B.kind == K_ROAD) {
        if (A.kind == K_POI || B.kind == K_POI || A.kind == K_GATE || B.kind == K_GATE ||
            A.kind == K_ENTRANCE || B.kind == K_ENTRANCE) return "室外步道 <-> 建筑入口";
        return "校园室外道路";
    }
    if (B.kind == K_ROOM)     return "楼内走廊 -> 房间/教室";
    if (B.kind == K_HALL)     return "入口 -> 一楼门厅";
    if (B.kind == K_ENTRANCE) return "选定教学楼入口";
    if (B.kind == K_GATE)     return "出楼栋大门";
    if (B.kind == K_ELEVATOR) return "走廊 -> 电梯口";
    if (B.kind == K_STAIR)    return "走廊 -> 楼梯口";
    if (B.kind == K_CORRIDOR) return "楼内水平通行";
    return "楼内通行";
}

/* UTF-8 显示宽度：中文按 2 列计，保证表格在终端里对齐。 */
int dispWidth(const char* s) {
    int w = 0; const unsigned char* p = (const unsigned char*)s;
    while (*p) {
        if (*p >= 0xE0) { w += 2; p += 3; }
        else if (*p >= 0x80) { w += 2; p += 2; }
        else { ++w; ++p; }
    }
    return w;
}
void printPad(const char* s, int width) {
    cout << s;
    int w = dispWidth(s);
    for (int i = w; i < width; ++i) cout << ' ';
}
const char* hr(int n) {
    static char buf[256];
    n = n > 250 ? 250 : n;
    for (int i = 0; i < n; ++i) buf[i] = '-';
    buf[n] = '\0';
    return buf;
}

/* 地点一览：编号即输入编号，新增 NODE 后自动追加，无需改菜单。 */
int placeCount() {
    int c = 0;
    for (int i = 0; i < G.vexnum; ++i) if (G.vexs[i].selectable) ++c;
    return c;
}
int placeNoToVex(int no) {
    int c = 0;
    for (int i = 0; i < G.vexnum; ++i)
        if (G.vexs[i].selectable && ++c == no) return i;
    return -1;
}
void showPlaces() {
    cout << "\n  +-----+----------+------------------------+------------------+\n"
         << "  | 编号| 图上编号 | 地点                   | 类型             |\n"
         << "  +-----+----------+------------------------+------------------+\n";
    int c = 0;
    for (int i = 0; i < G.vexnum; ++i) {
        if (!G.vexs[i].selectable) continue;
        ++c;
        const char* tp = "校园地点";
        if (G.vexs[i].kind == K_GATE) tp = "宿舍区";
        else if (G.vexs[i].kind == K_HALL) tp = "教学区";
        cout << "  | " << setw(3) << c << " | ";
        printPad(G.vexs[i].mapNo[0] ? G.vexs[i].mapNo : "-", 8);
        cout << " | "; printPad(G.vexs[i].name, 22);
        cout << " | "; printPad(tp, 16); cout << " |\n";
    }
    cout << "  +-----+----------+------------------------+------------------+\n"
         << "  共 " << c << " 个可选地点；可输入序号(1~N)、图上编号(如 01 / 38 / 42)、\n"
         << "  中文名称或内部编码。图上编号与校方《楼栋信息一览表》一致。\n";
}

/* ASCII 校园示意拓扑图：道路 '.'、路口 'o'、地点 [编号]、最短路径 '*'。
   纯字符自绘，不引用任何地图服务 / 瓦片 / 经纬度。 */
void drawMap(const int* path = NULL, int plen = 0) {
    const int W = 66, H = 21;
    static char cv[24][70];
    for (int r = 0; r < H; ++r) {
        for (int c = 0; c < W; ++c) cv[r][c] = ' ';
        cv[r][W] = '\0';
    }
    for (int c = 0; c < W; ++c) { cv[0][c] = '-'; cv[H - 1][c] = '-'; }
    for (int r = 0; r < H; ++r) { cv[r][0] = '|'; cv[r][W - 1] = '|'; }
    cv[0][0] = cv[0][W - 1] = cv[H - 1][0] = cv[H - 1][W - 1] = '+';
    /* 校区四至：西侧校河(~)；四门用 ASCII 标记，避免中文宽度破坏字符网格 */
    for (int r = 2; r < H - 2; ++r) cv[r][1] = '~';
    int mid = W / 2;
    const char* gN = "=N3="; const char* gS = "=S1=";
    for (size_t k = 0; gN[k]; ++k) cv[0][mid - 2 + (int)k] = gN[k];
    for (size_t k = 0; gS[k]; ++k) cv[H - 1][mid - 2 + (int)k] = gS[k];
    cv[H / 2][W - 3] = 'E'; cv[H / 2][W - 2] = '2';
    cv[H / 2][2] = 'W';
    auto PX = [W](double x) -> int { return 3 + (int)(x / MAP_X * (W - 8)); };
    auto PY = [H](double y) -> int { return 2 + (int)(y / MAP_Y * (H - 5)); };

    /* 画道路（细点线） */
    for (int i = 0; i < LINK_N; ++i) {
        int u = findVex(ROAD_LINKS[i][0]), v = findVex(ROAD_LINKS[i][1]);
        if (u < 0 || v < 0) continue;
        double x1 = G.vexs[u].x, y1 = G.vexs[u].y, x2 = G.vexs[v].x, y2 = G.vexs[v].y;
        for (int t = 0; t <= 60; ++t) {
            int px = PX(x1 + (x2 - x1) * t / 60.0), py = PY(y1 + (y2 - y1) * t / 60.0);
            if (py > 0 && py < H - 1 && px > 0 && px < W - 1 && cv[py][px] == ' ') cv[py][px] = '.';
        }
    }
    for (int i = 0; i < PLINK_N; ++i) {
        int u = findVex(PLACE_LINKS[i][0]), v = findVex(PLACE_LINKS[i][1]);
        if (u < 0 || v < 0) continue;
        double x1 = G.vexs[u].x, y1 = G.vexs[u].y, x2 = G.vexs[v].x, y2 = G.vexs[v].y;
        for (int t = 0; t <= 40; ++t) {
            int px = PX(x1 + (x2 - x1) * t / 40.0), py = PY(y1 + (y2 - y1) * t / 40.0);
            if (py > 0 && py < H - 1 && px > 0 && px < W - 1 && cv[py][px] == ' ') cv[py][px] = '.';
        }
    }
    /* 画高亮最短路径 */
    if (path && plen > 1) {
        for (int i = 0; i + 1 < plen; ++i) {
            double x1 = G.vexs[path[i]].x, y1 = G.vexs[path[i]].y;
            double x2 = G.vexs[path[i + 1]].x, y2 = G.vexs[path[i + 1]].y;
            for (int t = 0; t <= 60; ++t) {
                int px = PX(x1 + (x2 - x1) * t / 60.0), py = PY(y1 + (y2 - y1) * t / 60.0);
                if (py > 0 && py < H - 1 && px > 0 && px < W - 1 && cv[py][px] != '|') cv[py][px] = '*';
            }
        }
    }
    /* 画路口 */
    for (int i = 0; i < ROAD_N; ++i) {
        int px = PX(ROADS[i].x), py = PY(ROADS[i].y);
        if (py > 0 && py < H - 1 && px > 0 && px < W - 1) cv[py][px] = 'o';
    }
    /* 画地点标签 [编号] */
    int c = 0;
    for (int i = 0; i < G.vexnum; ++i) {
        if (!G.vexs[i].selectable) continue;
        ++c;
        char lab[10]; snprintf(lab, sizeof(lab), "[%d]", c);
        int px = PX(G.vexs[i].x), py = PY(G.vexs[i].y);
        for (size_t k = 0; lab[k]; ++k)
            if (py > 0 && py < H - 1 && px + (int)k > 0 && px + (int)k < W - 1)
                cv[py][px + k] = lab[k];
    }
    cout << "\n  河海大学常州新校区 · 校园导航示意图（拓扑示意，非地理底图）\n"
         << "  四至: 上 北门(3号门) / 下 南门(1号门) / 右 东门(2号门) / 左 西门·校河\n";
    for (int r = 0; r < H; ++r) cout << "  " << cv[r] << "\n";
    cout << "  图例:  . 室外步道    o 路口    ~ 西侧水系    [n] 地点序号    * 本次最短路径\n"
         << "         =N3= 北门(3号门)   =S1= 南门(1号门)   E2 东门(2号门)   W 西门\n"
         << "         地点序号与图上编号的对照见「地点一览」\n";
}

void printPathDetail(int s, int t, const int pre[], const double dist[]) {
    int path[MAXV], len = getPath(s, t, pre, path);
    if (len == 0) { cout << "  [提示] 两点之间暂无可达路径。\n"; return; }

    cout << fixed << setprecision(1);
    cout << "\n  +--------------------------------------------------------------------+\n"
         << "  | 起点: "; printPad(G.vexs[s].name, 30);
    cout << " 终点: "; printPad(G.vexs[t].name, 24); cout << "|\n"
         << "  +--------------------------------------------------------------------+\n";
    cout << "  最短等效距离 : " << setw(8) << dist[t] << " m\n"
         << "  预计步行耗时 : 约 " << int(dist[t] / WALK_SPD / 60) << " 分 "
         << int(dist[t] / WALK_SPD) % 60 << " 秒（按 1.3 m/s 折算）\n"
         << "  途经顶点数   : " << len << " 个，共 " << len - 1 << " 段\n\n";

    cout << "  分段路线（方向由上至下）:\n"
         << "  +-----+------------------------------------+------------------------+--------+\n"
         << "  | 段号| 起点 -> 终点                       | 语义                   | 距离   |\n"
         << "  +-----+------------------------------------+------------------------+--------+\n";
    double acc = 0; int elevSeg = 0;
    for (int i = 0; i + 1 < len; ++i) {
        int u = path[i], v = path[i + 1];
        double w = edgeWeight(u, v);  acc += w;
        const char* tag = stageName(u, v);
        if (strstr(tag, "电梯") != NULL) ++elevSeg;
        char seg[80];
        snprintf(seg, sizeof(seg), "%s->%s", G.vexs[u].name, G.vexs[v].name);
        cout << "  | " << setw(3) << i + 1 << " | "; printPad(seg, 34);
        cout << " | "; printPad(tag, 22);
        cout << " | " << setw(6) << w << " |\n";
    }
    cout << "  +-----+------------------------------------+------------------------+--------+\n";
    cout << "  累计校验: " << acc << " m ；电梯段 " << elevSeg << " 段；"
         << (fabs(acc - dist[t]) > 1e-6 ? "[警告] 累加与最短距离不一致！" : "累加与最短距离一致 OK") << "\n";
    cout << "\n  完整顶点序列（内部编码，便于核对图结构）:\n  ";
    for (int i = 0; i < len; ++i) cout << G.vexs[path[i]].code << (i + 1 < len ? " -> " : "\n");
    drawMap(path, len);
}

/* --------------------------- 八、输入解析 --------------------------- */
/* 统一解析：编号 / 中文名（含子串）/ 内部编码 / 宿舍号 / 教室号。
   v1.0 只能解析「宿舍号」与「A/B/C 教室号」，且不含 D 楼。 */
/* 统一解析：序号 / 图上编号 / 中文名（含子串）/ 内部编码 / 宿舍号 / 教室号。
   v2.1 修正：导览图编号 01 是图书馆，而序号 1 是 38号宿舍楼——
   带前导零或超出序号范围的纯数字一律按「图上编号」解析，避免两者混淆。 */
int parsePlace(const string& in) {
    if (in.empty()) return -1;
    bool allDigits = true;
    for (size_t i = 0; i < in.size(); ++i)
        if (!isdigit((unsigned char)in[i])) { allDigits = false; break; }
    if (allDigits) {
        int no = -1;
        sscanf(in.c_str(), "%d", &no);
        bool guideNo = (in.size() > 1 && in[0] == '0') || no > placeCount();
        if (!guideNo && no >= 1 && no <= placeCount()) return placeNoToVex(no);
        for (int i = 0; i < G.vexnum; ++i)             // 图上编号（原样，如 01）
            if (G.vexs[i].selectable && G.vexs[i].mapNo[0] &&
                strcmp(G.vexs[i].mapNo, in.c_str()) == 0) return i;
        if (no > 0) {                                   // 也允许省略前导零，如 38 / 42 / 54
            char buf[12]; snprintf(buf, sizeof(buf), "%d", no);
            for (int i = 0; i < G.vexnum; ++i)
                if (G.vexs[i].selectable && G.vexs[i].mapNo[0] &&
                    strcmp(G.vexs[i].mapNo, buf) == 0) return i;
        }
        return -1;
    }
    int v = findVex(in.c_str());                        // 内部编码精确匹配
    if (v >= 0) return v;
    for (int i = 0; i < G.vexnum; ++i)                 // 图上编号（02A / 36-41 等）
        if (G.vexs[i].selectable && G.vexs[i].mapNo[0] &&
            strcmp(G.vexs[i].mapNo, in.c_str()) == 0) return i;
    for (int i = 0; i < G.vexnum; ++i)                 // 中文名精确 / 子串匹配
        if (G.vexs[i].selectable && strstr(G.vexs[i].name, in.c_str()) != NULL) return i;

    char buf[CODE_LEN]; int f = 0, r = 0; char x = 0;
    if (sscanf(in.c_str(), "D38-%d-%d", &f, &r) == 2 ||
        sscanf(in.c_str(), "%d-%d", &f, &r) == 2) {   // 宿舍号 5-03 / D38-5-03
        if (f >= 1 && f <= DORM_F && r >= 1 && r <= DORM_R) {
            snprintf(buf, CODE_LEN, "D38-%d-R%02d", f, r); return findVex(buf);
        }
    }
    if (sscanf(in.c_str(), "%c-%d-%d", &x, &f, &r) == 3) {  // 教室号 D-3-02
        x = (char)toupper(x);
        bool ok = false;
        for (int k = 0; k < TEACH_N; ++k) if (x == BLD[k]) ok = true;
        if (ok && f >= 1 && f <= TCH_F && r >= 1 && r <= TCH_R) {
            snprintf(buf, CODE_LEN, "%c-%d-R%02d", x, f, r); return findVex(buf);
        }
    }
    return -1;
}

string prompt(const string& msg) {
    cout << "  " << msg;
    string s;
    if (!getline(cin, s)) return string();
    while (!s.empty() && (s[0] == ' ' || s[0] == '\t')) s.erase(0, 1);
    while (!s.empty() && (s[s.size() - 1] == ' ' || s[s.size() - 1] == '\t')) s.erase(s.size() - 1);
    return s;
}

/* --------------------------- 九、功能模块 --------------------------- */
/* 模块 1：地点 -> 地点（师生最常用的通用查询，v1.0 完全缺失）。 */
void queryPlaceToPlace() {
    showPlaces();
    string a = prompt("请输入起点（序号 / 图上编号 / 名称，如 01 或 图书馆）: ");
    if (a.empty()) return;
    string b = prompt("请输入终点（序号 / 图上编号 / 名称，如 42 或 2食堂）: ");
    if (b.empty()) return;
    int s = parsePlace(a), t = parsePlace(b);
    if (s < 0 || t < 0) { cout << "  [错误] 起点或终点无法识别，请对照上表重新输入。\n"; return; }
    static double dist[MAXV]; static int pre[MAXV];
    dijkstraHeap(s, dist, pre);
    if (dist[t] >= INF / 2) { cout << "  [提示] 两点之间暂无可达路径。\n"; return; }
    printPathDetail(s, t, pre, dist);
}

/* 模块 2：精确到「宿舍房间 / 教学楼教室」的查询（保留 v1.0 核心场景）。 */
void queryRoomToClass() {
    cout << "  宿舍号示例: 5-03 / D38-5-03 / 38号宿舍楼    教室号示例: D-3-02 / A-1-01\n";
    string a = prompt("请输入起点: ");
    string b = prompt("请输入终点: ");
    int s = parsePlace(a), t = parsePlace(b);
    if (s < 0 || t < 0) { cout << "  [错误] 编号非法或不存在。\n"; return; }
    static double dist[MAXV]; static int pre[MAXV];
    dijkstraHeap(s, dist, pre);
    if (dist[t] >= INF / 2) { cout << "  [提示] 目标不可达。\n"; return; }
    printPathDetail(s, t, pre, dist);
}

/* 模块 3：一次 Dijkstra 批量给出到 A/B/C/D 四座楼 16 个入口的距离，
   并标出每座楼的最近入口（体现「一次求解、多目标复用」）。 */
void queryAllEntrances() {
    string a = prompt("请输入起点（编号 / 宿舍号 / 名称）: ");
    int s = parsePlace(a);
    if (s < 0) { cout << "  [错误] 起点无法识别。\n"; return; }
    static double dist[MAXV]; static int pre[MAXV];
    dijkstraHeap(s, dist, pre);
    static const char* DIR[4] = { "东门", "西门", "南门", "北门" };
    static const char* DC[4] = { "E", "W", "S", "N" };
    cout << fixed << setprecision(1);
    cout << "\n  从「" << G.vexs[s].name << "」到各教学楼一楼入口的最短等效距离:\n"
         << "  +------+--------+--------+--------+--------+------------------+\n"
         << "  | 楼栋 | 东门   | 西门   | 南门   | 北门   | 自动选中最近入口 |\n"
         << "  +------+--------+--------+--------+--------+------------------+\n";
    for (int k = 0; k < TEACH_N; ++k) {
        char X = BLD[k];
        cout << "  |  " << X << "   |";
        int best = 0; double bd = INF;
        for (int e = 0; e < 4; ++e) {
            char code[CODE_LEN]; snprintf(code, CODE_LEN, "%c-%s", X, DC[e]);
            int v = findVex(code);
            double d = (v >= 0 ? dist[v] : INF);
            if (v >= 0 && d < bd) { bd = d; best = e; }
            cout << " " << setw(6) << (d >= INF / 2 ? -1.0 : d) << " |";
        }
        char sel[40]; snprintf(sel, sizeof(sel), "%s %.1f m", DIR[best], bd);
        cout << " "; printPad(sel, 16); cout << " |\n";
    }
    cout << "  +------+--------+--------+--------+--------+------------------+\n"
         << "  说明: 入口是普通顶点，Dijkstra 自动选择总代价最小者，代码中无分支特判。\n";
}

/* 模块 4：朴素版 vs 堆优化版全源对拍 + 计时（课程设计对比实验）。 */
void compareTwoVersions() {
    string a = prompt("请输入起点（直接回车则用 38号宿舍楼）: ");
    int s = a.empty() ? findVex("D38-GATE") : parsePlace(a);
    if (s < 0) { cout << "  [错误] 起点无法识别。\n"; return; }
    static double d1[MAXV], d2[MAXV]; static int p1[MAXV], p2[MAXV];
    const int REP = 200;
    clock_t t0 = clock();
    for (int i = 0; i < REP; ++i) dijkstraBasic(s, d1, p1);
    clock_t t1 = clock();
    for (int i = 0; i < REP; ++i) dijkstraHeap(s, d2, p2);
    clock_t t2 = clock();
    double maxDiff = 0; int bad = 0;
    for (int i = 0; i < G.vexnum; ++i) {
        double diff = fabs(d1[i] - d2[i]);
        if (diff > maxDiff) maxDiff = diff;
        if (diff > 1e-6) ++bad;
    }
    double msB = double(t1 - t0) / CLOCKS_PER_SEC * 1000;
    double msH = double(t2 - t1) / CLOCKS_PER_SEC * 1000;
    cout << fixed << setprecision(3);
    cout << "\n  图规模: n = " << G.vexnum << " 个顶点, m = " << G.edgenum << " 条无向边\n"
         << "  朴素 Dijkstra  O(n^2 + m)      总 " << msB << " ms / " << REP << " 次 = "
         << setprecision(4) << msB / REP << " ms/次\n"
         << "  堆优化 Dijkstra O((n+m)log m)  总 " << setprecision(3) << msH << " ms / " << REP << " 次 = "
         << setprecision(4) << msH / REP << " ms/次\n"
         << "  结果不一致顶点数: " << bad << "   最大距离差: " << maxDiff << "\n"
         << "  结论: " << (bad == 0 ? "两版结果完全一致 OK" : "[警告] 两版结果不一致，请检查！") << "\n"
         << "  说明: 稀疏图 + 邻接表下，堆版只需遍历真实出边，复杂度优于朴素版；\n"
         << "        计时受机器与编译器影响，仅作同环境相对比较，不代表生产性能。\n";
}

/* 模块 5：查看图规模与内部顶点（便于答辩讲解建模）。 */
void showGraphInfo() {
    int cnt[9] = { 0 };
    for (int i = 0; i < G.vexnum; ++i) ++cnt[G.vexs[i].kind];
    cout << "\n  顶点总数 " << G.vexnum << "，无向边 " << G.edgenum
         << "，邻接表表项 " << G.ecnt << "（稀疏度 "
         << fixed << setprecision(2) << 100.0 * G.edgenum / (G.vexnum * (G.vexnum - 1) / 2.0) << "%）\n"
         << "  可选地点 " << cnt[K_POI] + cnt[K_GATE] + cnt[K_HALL]
         << " / 路口 " << cnt[K_ROAD] << " / 入口 " << cnt[K_ENTRANCE]
         << " / 门厅 " << cnt[K_HALL] << " / 走廊 " << cnt[K_CORRIDOR]
         << " / 房间教室 " << cnt[K_ROOM] << " / 电梯口 " << cnt[K_ELEVATOR]
         << " / 楼梯口 " << cnt[K_STAIR] << "\n"
         << "  存储: 邻接表 O(n+m)；哈希索引均摊 O(1) 查找；最小堆动态扩容。\n";
    drawMap();
}

/* --------------------------- 十、内置正确性自检 --------------------------- */
int selfTest() {
    cout << "===== 内置正确性自检 (--selftest) =====\n";
    int fail = 0; long long checks = 0;
    static double d1[MAXV], d2[MAXV]; static int p1[MAXV], p2[MAXV], path[MAXV];

    /* 1) 所有权非负，且邻接表双向对称 */
    for (int u = 0; u < G.vexnum; ++u)
        for (int e = G.head[u]; e != -1; e = G.edges[e].next) {
            ++checks;
            if (G.edges[e].w < 0) { ++fail; cout << "  [FAIL] 负权边\n"; }
            if (fabs(edgeWeight(G.edges[e].to, u) - G.edges[e].w) > 1e-9) {
                ++fail; cout << "  [FAIL] 无向边不对称\n";
            }
        }

    /* 2) 全源两版 Dijkstra 对拍 + 松弛不等式 + 路径回溯一致性 */
    for (int s = 0; s < G.vexnum; ++s) {
        dijkstraBasic(s, d1, p1);
        dijkstraHeap(s, d2, p2);
        for (int i = 0; i < G.vexnum; ++i) {
            ++checks;
            if (fabs(d1[i] - d2[i]) > 1e-6) {
                if (fail < 5) cout << "  [FAIL] 源 " << G.vexs[s].code << " 到 "
                                   << G.vexs[i].code << " 两版不一致\n";
                ++fail;
            }
        }
        ++checks;
        if (d1[s] != 0.0) { ++fail; cout << "  [FAIL] 起点到自身距离非 0\n"; }
        for (int u = 0; u < G.vexnum; ++u)
            for (int e = G.head[u]; e != -1; e = G.edges[e].next) {
                int v = G.edges[e].to; ++checks;
                if (d1[u] < INF / 2 && d1[v] > d1[u] + G.edges[e].w + 1e-6) {
                    if (fail < 5) cout << "  [FAIL] 松弛不等式被破坏\n";
                    ++fail;
                }
            }
        /* 抽 3 个终点验证「分段累加 == dist」 */
        for (int k = 0; k < 3; ++k) {
            int t = (s + k * (G.vexnum / 3) + 1) % G.vexnum;
            if (d1[t] >= INF / 2) continue;
            int len = getPath(s, t, p2, path);
            ++checks;
            if (len == 0) { ++fail; cout << "  [FAIL] 路径回溯失败\n"; continue; }
            double acc = 0;
            for (int i = 0; i + 1 < len; ++i) acc += edgeWeight(path[i], path[i + 1]);
            if (fabs(acc - d2[t]) > 1e-6) {
                ++fail; cout << "  [FAIL] 分段累加 != 最短距离\n";
            }
        }
    }

    /* 3) 不可达边界：临时加入孤立顶点 */
    int iso = addVex("__ISOLATED__", "自检孤立点", K_POI, 99, 59, false);
    if (iso >= 0) {
        dijkstraHeap(findVex("D38-GATE"), d2, p2);
        ++checks;
        if (d2[iso] < INF / 2) { ++fail; cout << "  [FAIL] 孤立点被判为可达\n"; }
        int len = getPath(findVex("D38-GATE"), iso, p2, path);
        ++checks;
        if (len != 0) { ++fail; cout << "  [FAIL] 不可达点仍回溯出路径\n"; }
    }

    /* 4) 打印一条可人工核对的样例路线 */
    int s = findVex("D38-GATE"), t = findVex("LIB");
    dijkstraHeap(s, d2, p2);
    int len = getPath(s, t, p2, path);
    cout << fixed << setprecision(1);
    cout << "\n  样例: 38号宿舍楼 -> 图书馆 = " << d2[t] << " m，途经 " << len << " 个顶点\n  路径: ";
    for (int i = 0; i < len; ++i) cout << G.vexs[path[i]].code << (i + 1 < len ? " -> " : "\n");

    cout << "\n  检查项 " << checks << " 条，失败 " << fail << " 条 -> "
         << (fail == 0 ? "ALL PASS" : "FAILED") << "\n";
    cout << "===== 自检结束 =====\n";
    return fail == 0 ? 0 : 1;
}

/* --------------------------- 十一、主流程 --------------------------- */
void setupConsole() {
#ifdef _WIN32
    SetConsoleOutputCP(65001);        // 源码 UTF-8，控制台同步为 UTF-8 (CP_UTF8)
    SetConsoleCP(65001);
#endif
}

void showBanner() {
    cout << "\n"
         << "  ====================================================================\n"
         << "    河海大学常州新校区（长荡湖校区） · 校园导航系统\n"
         << "    数据结构课程设计 · 选题十三   校核版 v2.1\n"
         << "  ====================================================================\n"
         << "    邻接表 + 哈希索引 + 手写最小堆 + Dijkstra 最短路径\n"
         << "    地图依据: 校方《楼栋信息一览表》(01图书馆 / 02公共教学楼 / 19·42·54食堂)\n"
         << "    图规模: " << G.vexnum << " 个顶点 / " << G.edgenum << " 条无向边 / "
         << placeCount() << " 个可选地点\n"
         << "    提示: 若中文显示为乱码，请先执行  chcp 65001  或改用 Windows Terminal\n"
         << "  ====================================================================\n";
}

int main(int argc, char** argv) {
    setupConsole();
    initGraph();
    buildCampus();
    loadMapFile("map_data.txt");
    if (argc > 1 && strcmp(argv[1], "--selftest") == 0) return selfTest();
    if (argc > 1 && strcmp(argv[1], "--export") == 0) { saveMapFile("map_export.txt"); return 0; }

    showBanner();
    while (true) {
        cout << "\n  +--------------------------------------------------------------+\n"
             << "  |                        功 能 菜 单                          |\n"
             << "  +--------------------------------------------------------------+\n"
             << "  |  1. 地点导航     编号选起点/终点，任意两点最短路线  << 推荐   |\n"
             << "  |  2. 精确查询     宿舍房间 / 教学楼教室 自由组合查询          |\n"
             << "  |  3. 入口对比     一次 Dijkstra 给出 A/B/C/D 16 个入口距离     |\n"
             << "  |  4. 算法对拍     朴素版 vs 堆优化版 结果一致性与耗时          |\n"
             << "  |  5. 校园地图     查看示意拓扑图与地点一览                    |\n"
             << "  |  6. 图信息       顶点/边规模与各类顶点统计                   |\n"
             << "  |  7. 重载扩展     重新读取 map_data.txt（新增地点/道路）        |\n"
             << "  |  8. 导出路网     保存当前路网到 map_export.txt                |\n"
             << "  |  0. 退出                                                     |\n"
             << "  +--------------------------------------------------------------+\n"
             << "  请选择: ";
        string line;
        if (!getline(cin, line)) break;
        int op = -1;
        if (sscanf(line.c_str(), "%d", &op) != 1) { cout << "  [提示] 请输入数字编号。\n"; continue; }
        if (op == 0) { cout << "\n  感谢使用，再见！\n"; break; }
        switch (op) {
        case 1: queryPlaceToPlace();  break;
        case 2: queryRoomToClass();   break;
        case 3: queryAllEntrances();  break;
        case 4: compareTwoVersions(); break;
        case 5: showPlaces(); drawMap(); break;
        case 6: showGraphInfo();      break;
        case 7: loadMapFile("map_data.txt"); showBanner(); break;
        case 8: saveMapFile("map_export.txt"); break;
        default: cout << "  [提示] 无效选项，请输入 0~8。\n";
        }
    }
    return 0;
}

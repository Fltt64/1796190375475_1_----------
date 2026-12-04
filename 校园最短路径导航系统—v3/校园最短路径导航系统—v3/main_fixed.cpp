// ============================================================================
// 校园最短路径导航系统（整理版）· C++ 主程序
//
//   数据：data/*.csv（三张图：室外图 / 宿舍图 / 教学楼图）
//   算法：邻接表（vector 实现）+ Dijkstra 单源最短路 + 路径还原 + 语义分段
//
//   编译：g++ -std=c++11 main.cpp -o main.exe -lws2_32
//         （注意：本机 MinGW 的 getline 在 -O1/-O2/-O3 下会崩溃，请勿加优化）
//   运行：main.exe                      交互式查询
//         main.exe 图书馆 A105          命令行直接查一条
//         main.exe --selftest           自检（边校验 / 非负 / 连通性 / 路径对拍）
//         main.exe --export             导出 map_data.json
//         main.exe --serve              启动网页后端（打开 http://localhost:8080/）
// ============================================================================
#include <iostream>
#include <fstream>
#include <sstream>
#include <iomanip>
#include <string>
#include <vector>
#include <map>
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <ctime>
#ifdef _WIN32
#define NOMINMAX
#include <winsock2.h>
#include <ws2tcpip.h>
extern "C" int __stdcall SetConsoleOutputCP(unsigned int);   // 避免引入 windows.h 造成命名冲突
extern "C" int __stdcall SetConsoleCP(unsigned int);
#endif
using namespace std;

const double INF = 1e18;
const double WALK_SPD = 1.3;

// ---------------------------------------------------------------- 顶点/图
struct Vex {
    string id, name, type;
    int    floor = 0;
    int    selectable = 0;
    double gx = 0, gy = 0;      // 室外网格坐标（室外节点 / 正门）
    double fx = 0, fy = 0;      // 楼层平面坐标（室内 / 宿舍节点）
    bool   hasG = false, hasF = false;
};

struct Edge { int to; double w; string kind; };

struct Graph {
    vector<Vex>            vex;
    vector<vector<Edge>>    adj;
    map<string, int>       idx;     // 编号 -> 下标
};

// ---------------------------------------------------------------- CSV 工具
vector<string> splitCsv(const string &line) {
    vector<string> out;
    string cur;
    for (char c : line) {
        if (c == ',') { out.push_back(cur); cur.clear(); }
        else cur += c;
    }
    out.push_back(cur);
    return out;
}

static double toD(const string &s) { return atof(s.c_str()); }
static int    toI(const string &s) { return atoi(s.c_str()); }

// ---------------------------------------------------------------- 建图
int addVex(Graph &g, const string &id) {
    map<string,int>::iterator it = g.idx.find(id);
    if (it != g.idx.end()) return it->second;
    int k = (int)g.vex.size();
    g.vex.push_back(Vex());
    g.vex[k].id = id;
    g.adj.push_back(vector<Edge>());
    g.idx[id] = k;
    return k;
}

// 读节点表；outdoor=true 表示填 gx/gy，否则填 fx/fy
void loadNodes(Graph &g, const string &path, bool outdoor) {
    ifstream f(path.c_str());
    if (!f) { cerr << "[错误] 打不开 " << path << "\n"; return; }
    string line;
    getline(f, line);                       // 跳过表头
    while (getline(f, line)) {
        if (line.empty()) continue;
        vector<string> c = splitCsv(line);
        if (c.size() < 6) continue;
        int k = addVex(g, c[0]);
        Vex &v = g.vex[k];
        v.name = c[1];
        v.type = c[2];
        if (outdoor) {
            v.gx = toD(c[3]); v.gy = toD(c[4]);
            v.hasG = true;
            v.floor = 0;
            v.selectable = max(v.selectable, toI(c[5]));
        } else {
            v.fx = toD(c[3]); v.fy = toD(c[4]);
            v.hasF = true;
            v.floor = toI(c[5]);
            v.selectable = max(v.selectable, toI(c[6]));
        }
    }
}

void loadEdges(Graph &g, const string &path) {
    ifstream f(path.c_str());
    if (!f) { cerr << "[错误] 打不开 " << path << "\n"; return; }
    string line;
    getline(f, line);
    while (getline(f, line)) {
        if (line.empty()) continue;
        vector<string> c = splitCsv(line);
        if (c.size() < 4) continue;
        map<string,int>::iterator ia = g.idx.find(c[0]);
        map<string,int>::iterator ib = g.idx.find(c[1]);
        if (ia == g.idx.end() || ib == g.idx.end()) {
            cerr << "[警告] 边端点不存在：" << c[0] << " - " << c[1] << "\n";
            continue;
        }
        double w = toD(c[2]);
        string kind = c[3];
        g.adj[ia->second].push_back(Edge{ ib->second, w, kind });
        g.adj[ib->second].push_back(Edge{ ia->second, w, kind });
    }
}

void load(Graph &g) {
    loadNodes(g, "data/outdoor_nodes.csv", true);
    loadNodes(g, "data/indoor_nodes.csv",  false);
    loadEdges(g, "data/outdoor_edges.csv");
    loadEdges(g, "data/indoor_edges.csv");
}

// ---------------------------------------------------------------- Dijkstra
void dijkstra(const Graph &g, int s, vector<double> &dist, vector<int> &prev) {
    int n = (int)g.vex.size();
    dist.assign(n, INF);
    prev.assign(n, -1);
    vector<char> done(n, 0);
    dist[s] = 0;
    for (int i = 0; i < n; ++i) {
        int u = -1; double best = INF;
        for (int j = 0; j < n; ++j)
            if (!done[j] && dist[j] < best) { best = dist[j]; u = j; }
        if (u < 0) break;
        done[u] = 1;
        for (size_t e = 0; e < g.adj[u].size(); ++e) {
            const Edge &a = g.adj[u][e];
            if (dist[u] + a.w < dist[a.to]) {
                dist[a.to] = dist[u] + a.w;
                prev[a.to] = u;
            }
        }
    }
}

// ---------------------------------------------------------------- 语义分段
static string segName(const Graph &g, int u, int v) {
    const Vex &A = g.vex[u], &B = g.vex[v];
    int fa = A.floor, fb = B.floor;
    if (fa && fb && fa != fb) {
        bool up = fb > fa;
        if (A.type == "elevator") return up ? "乘电梯上行" : "乘电梯下行";
        if (A.type == "stair")    return up ? "走楼梯上行" : "走楼梯下行";
        return up ? "上楼" : "下楼";
    }
    if (fa == 0 && fb > 0) return "进入楼栋";
    if (fa > 0 && fb == 0) return "走出楼栋";
    if (fa == 0 && fb == 0)
        return (A.type == "road" && B.type == "road") ? "校园道路" : "室外步道";
    if (B.type == "room")     return "进入教室/房间";
    if (B.type == "gate" || B.type == "exit") return "到出入口";
    if (B.type == "wc")       return "到卫生间";
    if (B.type == "elevator") return "到电梯口";
    if (B.type == "stair")    return "到楼梯口";
    return "楼内走廊";
}

// ---------------------------------------------------------------- 查询
vector<int> findIds(const Graph &g, const string &q) {
    vector<int> out;
    map<string,int>::const_iterator it = g.idx.find(q);
    if (it != g.idx.end()) { out.push_back(it->second); return out; }
    for (int i = 0; i < (int)g.vex.size(); ++i) {
        const Vex &v = g.vex[i];
        string shortId = v.id;
        size_t p = shortId.rfind('-');
        if (p != string::npos) shortId = shortId.substr(p + 1);
        if (v.id.find(q) != string::npos || v.name.find(q) != string::npos || shortId == q)
            out.push_back(i);
    }
    return out;
}

// 返回下标；找不到返回 -1；多个候选时交互选择（interactive=false 取第一个）
int resolve(Graph &g, const string &q, bool interactive) {
    vector<int> cand = findIds(g, q);
    if (cand.empty()) { cout << "  [错误] 找不到「" << q << "」\n"; return -1; }
    if (cand.size() == 1) return cand[0];
    cout << "  「" << q << "」匹配 " << cand.size() << " 个：\n";
    for (size_t i = 0; i < cand.size(); ++i)
        cout << "    " << i + 1 << ". " << g.vex[cand[i]].id << "  " << g.vex[cand[i]].name << "\n";
    if (!interactive) return cand[0];
    int k = 0;
    cout << "  输入序号：";
    if (!(cin >> k)) return -1;
    if (k >= 1 && k <= (int)cand.size()) return cand[k - 1];
    return -1;
}

void printRoute(const Graph &g, int s, int t) {
    vector<double> dist;
    vector<int> prev;
    dijkstra(g, s, dist, prev);
    if (dist[t] >= INF) { cout << "  [结果] 两点不连通。\n"; return; }
    vector<int> path;
    for (int v = t; v != -1; v = prev[v]) path.push_back(v);
    reverse(path.begin(), path.end());

    cout << "\n  起点：" << g.vex[s].name << "（" << g.vex[s].id << "）\n";
    cout << "  终点：" << g.vex[t].name << "（" << g.vex[t].id << "）\n";
    double sec = dist[t] / WALK_SPD;
    cout << "  等效路程：" << dist[t] << " m    预计步行：约 "
         << (int)(sec / 60) << " 分 " << (int)fmod(sec, 60) << " 秒\n";
    cout << "  " << string(66, '-') << "\n";
    double acc = 0;
    for (size_t i = 0; i + 1 < path.size(); ++i) {
        int u = path[i], v = path[i + 1];
        double w = 0;
        for (size_t e = 0; e < g.adj[u].size(); ++e)
            if (g.adj[u][e].to == v) { w = g.adj[u][e].w; break; }
        acc += w;
        cout << "  " << setw(2) << i + 1 << ". " << g.vex[u].id << " -> " << g.vex[v].id
             << "   " << fixed << setprecision(1) << setw(7) << w << " m   ["
             << segName(g, u, v) << "]  (累计 " << acc << ")\n";
    }
}

// ---------------------------------------------------------------- 导出 JSON
static string esc(const string &s) {
    string out;
    for (size_t i = 0; i < s.size(); ++i) {
        char c = s[i];
        if (c == '"') out += "\\\"";
        else if (c == '\\') out += "\\\\";
        else out += c;
    }
    return out;
}

static string buildDataJson(const Graph &g) {
    ostringstream f;
    f << "{\"nodes\":{";
    bool first = true;
    for (size_t i = 0; i < g.vex.size(); ++i) {
        const Vex &v = g.vex[i];
        if (!first) f << ",";
        first = false;
        f << "\"" << esc(v.id) << "\":{\"name\":\"" << esc(v.name)
          << "\",\"type\":\"" << v.type << "\",\"floor\":" << v.floor
          << ",\"selectable\":" << v.selectable;
        if (v.hasG) f << ",\"gx\":" << v.gx << ",\"gy\":" << v.gy;
        if (v.hasF) f << ",\"fx\":" << v.fx << ",\"fy\":" << v.fy;
        f << "}";
    }
    f << "},\"edges\":[";
    first = true;
    for (size_t i = 0; i < g.vex.size(); ++i) {
        for (size_t e = 0; e < g.adj[i].size(); ++e) {
            int j = g.adj[i][e].to;
            if ((int)i >= j) continue;   // 无向边只写一次
            if (!first) f << ",";
            first = false;
            f << "{\"a\":\"" << esc(g.vex[i].id) << "\",\"b\":\"" << esc(g.vex[j].id)
              << "\",\"w\":" << g.adj[i][e].w << ",\"kind\":\"" << g.adj[i][e].kind << "\"}";
        }
    }
    f << "]}";
    return f.str();
}

static string buildRouteJson(const Graph &g, int s, int t) {
    vector<double> dist; vector<int> prev;
    dijkstra(g, s, dist, prev);
    if (dist[t] >= INF) return "{\"error\":\"unreachable\"}";
    vector<int> path;
    for (int v = t; v != -1; v = prev[v]) path.push_back(v);
    reverse(path.begin(), path.end());
    ostringstream o;
    o << "{\"dist\":" << dist[t] << ",\"path\":[";
    for (size_t i = 0; i < path.size(); ++i) {
        if (i) o << ",";
        o << "\"" << esc(g.vex[path[i]].id) << "\"";
    }
    o << "],\"steps\":[";
    for (size_t i = 0; i + 1 < path.size(); ++i) {
        if (i) o << ",";
        int u = path[i], v = path[i + 1];
        double w = 0;
        for (size_t e = 0; e < g.adj[u].size(); ++e)
            if (g.adj[u][e].to == v) { w = g.adj[u][e].w; break; }
        o << "{\"a\":\"" << esc(g.vex[u].id) << "\",\"b\":\"" << esc(g.vex[v].id)
          << "\",\"w\":" << w << ",\"seg\":\"" << esc(segName(g, u, v)) << "\"}";
    }
    o << "]}";
    return o.str();
}

// ---------------------------------------------------------------- 本地 HTTP 服务
#ifdef _WIN32
static int hexval(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}
static string urlDecode(const string &s) {
    string out;
    for (size_t i = 0; i < s.size(); ++i) {
        if (s[i] == '%' && i + 2 < s.size()) {
            int h = hexval(s[i + 1]), l = hexval(s[i + 2]);
            if (h >= 0 && l >= 0) { out += (char)((h << 4) | l); i += 2; continue; }
        }
        out += (s[i] == '+') ? ' ' : s[i];
    }
    return out;
}
static void sendResp(SOCKET c, const string &ctype, const string &body) {
    string h = "HTTP/1.1 200 OK\r\nContent-Type: " + ctype +
               "; charset=utf-8\r\nContent-Length: " + to_string(body.size()) +
               "\r\nConnection: close\r\n\r\n";
    send(c, h.c_str(), (int)h.size(), 0);
    send(c, body.c_str(), (int)body.size(), 0);
}
static string readFile(const string &path) {
    ifstream f(path.c_str());
    if (!f) return "";
    ostringstream ss; ss << f.rdbuf();
    return ss.str();
}

void serve(Graph &g) {
    WSADATA wsa;
    WSAStartup(MAKEWORD(2, 2), &wsa);
    SOCKET srv = socket(AF_INET, SOCK_STREAM, 0);
    sockaddr_in addr; memset(&addr, 0, sizeof(addr));
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    addr.sin_port = htons(8080);
    if (bind(srv, (sockaddr*)&addr, sizeof(addr)) != 0) {
        cerr << "[错误] 端口 8080 绑定失败（可能已被占用）。\n";
        return;
    }
    listen(srv, 8);
    cout << "后端已启动：用浏览器打开 http://localhost:8080/  （Ctrl+C 退出）\n";
    string html = readFile("campus_map.html");
    while (true) {
        SOCKET c = accept(srv, NULL, NULL);
        if (c == INVALID_SOCKET) continue;
        char buf[8192];
        int n = recv(c, buf, sizeof(buf) - 1, 0);
        if (n <= 0) { closesocket(c); continue; }
        buf[n] = 0;
        string req(buf);
        size_t p1 = req.find(' ');
        size_t p2 = (p1 == string::npos) ? string::npos : req.find(' ', p1 + 1);
        string target = (p1 != string::npos && p2 != string::npos)
                        ? req.substr(p1 + 1, p2 - p1 - 1) : "/";
        string path = target, query;
        size_t qm = target.find('?');
        if (qm != string::npos) { path = target.substr(0, qm); query = target.substr(qm + 1); }

        if (path == "/data") {
            sendResp(c, "application/json", buildDataJson(g));
        } else if (path == "/route") {
            string from, to;
            size_t fp = query.find("from="), tp = query.find("to=");
            if (fp != string::npos) { from = query.substr(fp + 5); size_t a = from.find('&'); if (a != string::npos) from = from.substr(0, a); }
            if (tp != string::npos) { to = query.substr(tp + 3); size_t a = to.find('&'); if (a != string::npos) to = to.substr(0, a); }
            from = urlDecode(from); to = urlDecode(to);
            map<string, int>::iterator is = g.idx.find(from), it = g.idx.find(to);
            if (is == g.idx.end() || it == g.idx.end())
                sendResp(c, "application/json", "{\"error\":\"not found\"}");
            else
                sendResp(c, "application/json", buildRouteJson(g, is->second, it->second));
        } else {
            if (html.empty()) sendResp(c, "text/plain", "campus_map.html 未找到");
            else sendResp(c, "text/html", html);
        }
        closesocket(c);
    }
}
#else
void serve(Graph &) { cerr << "[提示] 本机服务器仅在 Windows 下可用。\n"; }
#endif

// ---------------------------------------------------------------- 自检 / 导出
static double wOf(const Graph &g, int u, int v) {
    for (size_t k = 0; k < g.adj[u].size(); ++k)
        if (g.adj[u][k].to == v) return g.adj[u][k].w;
    return -1.0;
}

int selftest(Graph &g) {
    int nv = (int)g.vex.size();
    long long items = 0;
    int negW = 0;
    for (int u = 0; u < nv; ++u)
        for (size_t k = 0; k < g.adj[u].size(); ++k) {
            ++items;
            double w = g.adj[u][k].w;
            if (!(w >= 0) || w > 1e17) ++negW;
        }
    cout << "顶点：" << nv << "　邻接项：" << items
         << "（无向边约 " << items / 2 << "）\n";
    cout << "权值为负/异常的邻接项：" << negW << (negW ? "  <-- 有问题\n" : "  OK\n");

    vector<char> seen(nv, 0);
    vector<int> q;
    if (nv > 0) { q.push_back(0); seen[0] = 1; }
    for (size_t h = 0; h < q.size(); ++h) {
        int u = q[h];
        for (size_t k = 0; k < g.adj[u].size(); ++k) {
            int v = g.adj[u][k].to;
            if (!seen[v]) { seen[v] = 1; q.push_back(v); }
        }
    }
    int reach = 0;
    for (int i = 0; i < nv; ++i) reach += seen[i];
    cout << "连通性：" << reach << " / " << nv
         << (reach == nv ? "  ALL CONNECTED\n" : "  <-- 不连通\n");

    int pairs = 0, bad = 0;
    double worst = 0;
    int step = nv / 120 + 1;
    for (int s = 0; s < nv; s += step) {
        vector<double> dist; vector<int> prev;
        dijkstra(g, s, dist, prev);
        for (int t = 0; t < nv; t += step * 7 + 1) {
            if (dist[t] >= INF / 2) continue;
            ++pairs;
            double sum = 0; int cur = t, guard = 0;
            while (cur != s && guard++ < nv + 5) {
                int pr = prev[cur];
                if (pr < 0) break;
                double w = wOf(g, pr, cur);
                if (w < 0) { sum = -1e18; break; }
                sum += w;
                cur = pr;
            }
            double d = fabs(sum - dist[t]);
            if (cur != s || d > 1e-6) { ++bad; if (d > worst) worst = d; }
        }
    }
    cout << "路径累加对拍：" << pairs << " 对，不一致 " << bad
         << " 对，最大差 " << worst << "\n";
    cout << ((negW == 0 && reach == nv && bad == 0) ? "自检通过 ALL PASS\n" : "自检未通过\n");
    return 0;
}

void exportJson(const Graph &g, const string &path) {
    ofstream f(path.c_str());
    if (!f) { cerr << "[错误] 无法写入 " << path << "\n"; return; }
    string js = buildDataJson(g);
    f << js;
    cout << "已导出 " << path << "（" << js.size() << " 字节）\n";
}

// ---------------------------------------------------------------- 入口
int main(int argc, char **argv) {
#ifdef _WIN32
    SetConsoleOutputCP(65001);
    SetConsoleCP(65001);
#endif
    Graph g;
    load(g);

    if (argc >= 2 && strcmp(argv[1], "--selftest") == 0) { selftest(g); return 0; }
    if (argc >= 2 && strcmp(argv[1], "--export") == 0)   { exportJson(g, "map_data.json"); return 0; }
    if (argc >= 2 && strcmp(argv[1], "--serve") == 0)    { serve(g); return 0; }

    if (argc >= 3) {
        int s = resolve(g, argv[1], false);
        int t = resolve(g, argv[2], false);
        if (s >= 0 && t >= 0) printRoute(g, s, t);
        return 0;
    }

    cout << string(60, '=') << "\n";
    cout << "  校园最短路径导航系统（C++）· 数据：data/*.csv\n";
    int edgeCnt = 0;
    for (size_t i = 0; i < g.adj.size(); ++i) edgeCnt += (int)g.adj[i].size();
    edgeCnt /= 2;
    cout << "  图规模：节点 " << g.vex.size() << "，无向边 " << edgeCnt << "\n";
    cout << "  可查地点/路口/教室/宿舍，如：图书馆、38号宿舍楼、A105、C05\n";
    cout << "  输入 q 退出\n";
    cout << string(60, '=') << "\n";
    while (true) {
        string a, b;
        cout << "\n起点："; getline(cin, a);
        if (a == "q") break;
        int s = resolve(g, a, true);
        if (s < 0) continue;
        cout << "终点："; getline(cin, b);
        int t = resolve(g, b, true);
        if (t >= 0) printRoute(g, s, t);
    }
    return 0;
}

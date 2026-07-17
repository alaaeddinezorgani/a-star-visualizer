#include <raylib.h>
#include <vector>
#include <queue>
#include <unordered_set>
#include <cmath>
#include <algorithm>
#include <cstdio>

constexpr int SCREEN_WIDTH = 800;
constexpr int SCREEN_HEIGHT = 600;
constexpr int COLS = 20;
constexpr int ROWS = 15;
constexpr int CELL_SIZE = 40;

enum class CellType { Empty, Wall, Start, Goal, Open, Closed, Path };

struct Vec2i {
    int x, y;
    bool operator==(const Vec2i& o) const { return x == o.x && y == o.y; }
};

struct Vec2iHash {
    size_t operator()(const Vec2i& v) const { return v.x * 31 + v.y; }
};

struct Cell {
    CellType type = CellType::Empty;
    int gCost = 0;
    int hCost = 0;
    int fCost() const { return gCost + hCost; }
    Vec2i parent = {-1, -1};
};

Cell grid[ROWS][COLS];
Vec2i startPos = {1, 1};
Vec2i goalPos = {COLS - 2, ROWS - 2};
bool startPlaced = false;
bool goalPlaced = false;

enum class State { Idle, Searching, Paused, PathFound, NoPath };
State state = State::Idle;
int steps = 0;

struct PQEntry {
    int f;
    Vec2i pos;
    bool operator>(const PQEntry& o) const { return f > o.f; }
};

std::priority_queue<PQEntry, std::vector<PQEntry>, std::greater<PQEntry>> openQueue;
std::unordered_set<Vec2i, Vec2iHash> closedSet;
std::unordered_set<Vec2i, Vec2iHash> openSet;

int manhattan(const Vec2i& a, const Vec2i& b) {
    return std::abs(a.x - b.x) + std::abs(a.y - b.y);
}

Vec2i cellAt(int sx, int sy) {
    return {sx / CELL_SIZE, sy / CELL_SIZE};
}

void clearGrid() {
    for (int r = 0; r < ROWS; r++)
        for (int c = 0; c < COLS; c++)
            grid[r][c] = Cell{};
    startPlaced = false;
    goalPlaced = false;
}

void clearWalls() {
    for (int r = 0; r < ROWS; r++)
        for (int c = 0; c < COLS; c++)
            if (grid[r][c].type == CellType::Wall)
                grid[r][c].type = CellType::Empty;
}

void resetSearch() {
    while (!openQueue.empty()) openQueue.pop();
    closedSet.clear();
    openSet.clear();
    for (int r = 0; r < ROWS; r++)
        for (int c = 0; c < COLS; c++) {
            Cell& cell = grid[r][c];
            if (cell.type == CellType::Open || cell.type == CellType::Closed || cell.type == CellType::Path)
                cell.type = CellType::Empty;
            cell.gCost = 0;
            cell.hCost = 0;
            cell.parent = {-1, -1};
        }
    steps = 0;
}

void initSearch() {
    resetSearch();
    Vec2i s = startPos;
    grid[s.y][s.x].gCost = 0;
    grid[s.y][s.x].hCost = manhattan(s, goalPos);
    grid[s.y][s.x].parent = s;
    openQueue.push({grid[s.y][s.x].fCost(), s});
    openSet.insert(s);
    grid[s.y][s.x].type = CellType::Open;
    state = State::Searching;
}

void reconstructPath() {
    Vec2i current = goalPos;
    int len = 0;
    while (!(current == startPos)) {
        if (grid[current.y][current.x].type != CellType::Start && grid[current.y][current.x].type != CellType::Goal)
            grid[current.y][current.x].type = CellType::Path;
        current = grid[current.y][current.x].parent;
        len++;
    }
    state = State::PathFound;
}

void stepAStar() {
    if (openQueue.empty()) {
        state = State::NoPath;
        return;
    }

    Vec2i current = openQueue.top().pos;
    openQueue.pop();
    openSet.erase(current);

    if (current == goalPos) {
        reconstructPath();
        return;
    }

    closedSet.insert(current);
    if (grid[current.y][current.x].type != CellType::Start)
        grid[current.y][current.x].type = CellType::Closed;

    constexpr int dx[] = {1, -1, 0, 0};
    constexpr int dy[] = {0, 0, 1, -1};
    for (int i = 0; i < 4; i++) {
        int nx = current.x + dx[i];
        int ny = current.y + dy[i];
        if (nx < 0 || nx >= COLS || ny < 0 || ny >= ROWS) continue;
        if (grid[ny][nx].type == CellType::Wall) continue;
        Vec2i neighbor{nx, ny};
        if (closedSet.count(neighbor)) continue;

        int tentativeG = grid[current.y][current.x].gCost + 1;
        if (!openSet.count(neighbor)) {
            grid[ny][nx].gCost = tentativeG;
            grid[ny][nx].hCost = manhattan(neighbor, goalPos);
            grid[ny][nx].parent = current;
            openQueue.push({grid[ny][nx].fCost(), neighbor});
            openSet.insert(neighbor);
            if (grid[ny][nx].type != CellType::Goal)
                grid[ny][nx].type = CellType::Open;
        } else if (tentativeG < grid[ny][nx].gCost) {
            grid[ny][nx].gCost = tentativeG;
            grid[ny][nx].parent = current;
        }
    }
    steps++;
}

Color cellColor(CellType t) {
    switch (t) {
        case CellType::Empty:  return Color{245, 245, 245, 255};
        case CellType::Wall:   return Color{50, 50, 50, 255};
        case CellType::Start:  return Color{50, 200, 50, 255};
        case CellType::Goal:   return Color{220, 50, 50, 255};
        case CellType::Open:   return Color{130, 200, 255, 255};
        case CellType::Closed: return Color{180, 160, 220, 255};
        case CellType::Path:   return Color{255, 215, 0, 255};
    }
    return WHITE;
}

void setStart(Vec2i p) {
    if (p.x < 0 || p.x >= COLS || p.y < 0 || p.y >= ROWS) return;
    if (grid[p.y][p.x].type == CellType::Wall || grid[p.y][p.x].type == CellType::Goal) return;
    if (startPlaced) grid[startPos.y][startPos.x].type = CellType::Empty;
    startPos = p;
    grid[p.y][p.x].type = CellType::Start;
    startPlaced = true;
    if (state != State::Idle) resetSearch(); state = State::Idle;
}

void setGoal(Vec2i p) {
    if (p.x < 0 || p.x >= COLS || p.y < 0 || p.y >= ROWS) return;
    if (grid[p.y][p.x].type == CellType::Wall || grid[p.y][p.x].type == CellType::Start) return;
    if (goalPlaced) grid[goalPos.y][goalPos.x].type = CellType::Empty;
    goalPos = p;
    grid[p.y][p.x].type = CellType::Goal;
    goalPlaced = true;
    if (state != State::Idle) resetSearch(); state = State::Idle;
}

void toggleWall(Vec2i p) {
    if (p.x < 0 || p.x >= COLS || p.y < 0 || p.y >= ROWS) return;
    Cell& cell = grid[p.y][p.x];
    if (cell.type == CellType::Start || cell.type == CellType::Goal) return;
    if (cell.type == CellType::Wall) {
        cell.type = CellType::Empty;
    } else {
        cell.type = CellType::Wall;
    }
}

int main() {
    InitWindow(SCREEN_WIDTH, SCREEN_HEIGHT, "A* Visualizer");
    SetTargetFPS(60);

    clearGrid();
    setStart(startPos);
    setGoal(goalPos);

    bool mouseDown = false;
    bool wallPaintMode = false;

    while (!WindowShouldClose()) {
        Vec2i mouse = cellAt(GetMouseX(), GetMouseY());

        if (state == State::Idle || state == State::Paused) {
            if (IsMouseButtonPressed(MOUSE_BUTTON_RIGHT)) {
                setStart(mouse);
            }
            if (IsMouseButtonPressed(MOUSE_BUTTON_MIDDLE)) {
                setGoal(mouse);
            }
        }

        if (state == State::Idle) {
            if (IsMouseButtonDown(MOUSE_BUTTON_LEFT)) {
                if (!mouseDown) {
                    mouseDown = true;
                    Cell& cell = grid[mouse.y][mouse.x];
                    if (cell.type == CellType::Wall || cell.type == CellType::Empty) {
                        wallPaintMode = (cell.type == CellType::Empty);
                        toggleWall(mouse);
                    }
                } else {
                    Cell& cell = grid[mouse.y][mouse.x];
                    if (cell.type == CellType::Wall || cell.type == CellType::Empty) {
                        if ((wallPaintMode && cell.type == CellType::Empty) ||
                            (!wallPaintMode && cell.type == CellType::Wall)) {
                            toggleWall(mouse);
                        }
                    }
                }
            } else {
                mouseDown = false;
            }
        }

        if (IsKeyPressed(KEY_SPACE)) {
            if (state == State::Idle && startPlaced && goalPlaced) {
                initSearch();
            } else if (state == State::Searching) {
                state = State::Paused;
            } else if (state == State::Paused) {
                state = State::Searching;
            } else if (state == State::PathFound || state == State::NoPath) {
                clearGrid();
                setStart({1, 1});
                setGoal({COLS - 2, ROWS - 2});
            }
        }

        if (IsKeyPressed(KEY_R)) {
            clearGrid();
            setStart({1, 1});
            setGoal({COLS - 2, ROWS - 2});
            resetSearch();
            state = State::Idle;
        }

        if (IsKeyPressed(KEY_C)) {
            clearWalls();
            if (state != State::Idle) { resetSearch(); state = State::Idle; }
        }

        if (state == State::Searching) {
            stepAStar();
        }

        BeginDrawing();
        ClearBackground(RAYWHITE);

        for (int r = 0; r < ROWS; r++) {
            for (int c = 0; c < COLS; c++) {
                Color col = cellColor(grid[r][c].type);
                DrawRectangle(c * CELL_SIZE, r * CELL_SIZE, CELL_SIZE, CELL_SIZE, col);
                DrawRectangleLines(c * CELL_SIZE, r * CELL_SIZE, CELL_SIZE, CELL_SIZE,
                                   Color{200, 200, 200, 255});
            }
        }

        const char* statusText;
        Color statusColor;
        switch (state) {
            case State::Idle:
                statusText = "IDLE: LMB to place walls | RMB=Start | MMB=Goal | SPACE=Run | R=Reset | C=Clear walls";
                statusColor = DARKGRAY;
                break;
            case State::Searching: {
                char buf[64];
                snprintf(buf, sizeof(buf), "SEARCHING... Steps: %d", steps);
                statusText = buf;
                statusColor = BLUE;
                break;
            }
            case State::Paused: {
                char buf[64];
                snprintf(buf, sizeof(buf), "PAUSED (SPACE to resume)  Steps: %d", steps);
                statusText = buf;
                statusColor = ORANGE;
                break;
            }
            case State::PathFound: {
                int pathLen = 0;
                Vec2i c = goalPos;
                while (!(c == startPos)) {
                    c = grid[c.y][c.x].parent;
                    pathLen++;
                }
                char buf[64];
                snprintf(buf, sizeof(buf), "PATH FOUND! Length: %d  SPACE=Reset  R=Full reset", pathLen);
                statusText = buf;
                statusColor = GREEN;
                break;
            }
            case State::NoPath:
                statusText = "NO PATH FOUND!  SPACE=Reset  R=Full reset";
                statusColor = RED;
                break;
        }
        DrawText(statusText, 10, SCREEN_HEIGHT - 30, 14, statusColor);

        DrawText("[Legend]", 10, 5, 12, DARKGRAY);
        auto drawSwatch = [&](const char* label, Color c, int& x, int y) {
            DrawRectangle(x, y, 14, 14, c);
            DrawRectangleLines(x, y, 14, 14, GRAY);
            DrawText(label, x + 18, y - 1, 12, DARKGRAY);
            x += MeasureText(label, 12) + 40;
        };
        int legX = 10; int legY = 22;
        drawSwatch("Empty", Color{245,245,245,255}, legX, legY);
        drawSwatch("Wall", Color{50,50,50,255}, legX, legY);
        drawSwatch("Start", Color{50,200,50,255}, legX, legY);
        drawSwatch("Goal", Color{220,50,50,255}, legX, legY);
        drawSwatch("Open", Color{130,200,255,255}, legX, legY);
        drawSwatch("Closed", Color{180,160,220,255}, legX, legY);
        drawSwatch("Path", Color{255,215,0,255}, legX, legY);

        EndDrawing();
    }

    CloseWindow();
    return 0;
}

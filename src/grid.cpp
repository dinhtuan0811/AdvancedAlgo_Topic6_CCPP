#include "ccpp/grid.h"

#include <algorithm>
#include <fstream>
#include <queue>
#include <random>
#include <sstream>
#include <stdexcept>

namespace ccpp {

namespace {

bool is_obstacle_char(char ch) noexcept {
    return ch == '#' || ch == '@' || ch == 'O' || ch == 'T' || ch == 'W' || ch == '1';
}

void carve_rect(Grid& g, int r0, int c0, int r1, int c1, bool blocked) {
    for (int r = std::max(0, r0); r <= std::min(g.rows() - 1, r1); ++r) {
        for (int c = std::max(0, c0); c <= std::min(g.cols() - 1, c1); ++c) {
            g.set_obstacle(r, c, blocked);
        }
    }
}

} // namespace

Grid::Grid(int rows, int cols, uint8_t fill_obstacle)
    : rows_(rows), cols_(cols) {
    if (rows < 0 || cols < 0) {
        throw std::invalid_argument("Grid dimensions must be non-negative");
    }
    cells_.assign(static_cast<size_t>(rows) * static_cast<size_t>(cols), fill_obstacle ? 1u : 0u);
}

void Grid::set_obstacle(int r, int c, bool blocked) {
    if (!in_bounds(r, c)) {
        return;
    }
    cells_[index(r, c)] = blocked ? 1u : 0u;
}

size_t Grid::free_count() const noexcept {
    return static_cast<size_t>(std::count(cells_.begin(), cells_.end(), uint8_t{0}));
}

std::vector<Cell> Grid::neighbors4(const Cell& p) const {
    std::vector<Cell> out;
    out.reserve(4);
    for (int d = 0; d < 4; ++d) {
        const int nr = p.r + kDr[d];
        const int nc = p.c + kDc[d];
        if (is_free(nr, nc)) {
            out.push_back(Cell{nr, nc});
        }
    }
    return out;
}

std::vector<uint8_t> Grid::reachable_mask(const Cell& start) const {
    std::vector<uint8_t> vis(cells_.size(), 0);
    if (!is_free(start)) {
        return vis;
    }
    std::queue<Cell> q;
    vis[index(start)] = 1;
    q.push(start);
    while (!q.empty()) {
        const Cell cur = q.front();
        q.pop();
        for (int d = 0; d < 4; ++d) {
            const int nr = cur.r + kDr[d];
            const int nc = cur.c + kDc[d];
            if (!is_free(nr, nc)) {
                continue;
            }
            const size_t idx = index(nr, nc);
            if (!vis[idx]) {
                vis[idx] = 1;
                q.push(Cell{nr, nc});
            }
        }
    }
    return vis;
}

size_t Grid::reachable_free_count(const Cell& start) const {
    const auto vis = reachable_mask(start);
    return static_cast<size_t>(std::count(vis.begin(), vis.end(), uint8_t{1}));
}

Cell Grid::find_first_free() const {
    for (int r = 0; r < rows_; ++r) {
        for (int c = 0; c < cols_; ++c) {
            if (is_free(r, c)) {
                return Cell{r, c};
            }
        }
    }
    throw std::runtime_error("Grid has no free cells");
}

Grid Grid::from_ascii(const std::vector<std::string>& lines) {
    if (lines.empty()) {
        return Grid(0, 0);
    }
    int max_cols = 0;
    for (const auto& line : lines) {
        max_cols = std::max(max_cols, static_cast<int>(line.size()));
    }
    Grid g(static_cast<int>(lines.size()), max_cols, 0);
    for (int r = 0; r < g.rows(); ++r) {
        for (int c = 0; c < static_cast<int>(lines[r].size()); ++c) {
            g.set_obstacle(r, c, is_obstacle_char(lines[r][c]));
        }
    }
    return g;
}

Grid Grid::load_movingai_map(const std::string& filepath) {
    std::ifstream in(filepath);
    if (!in) {
        throw std::runtime_error("Failed to open MovingAI map: " + filepath);
    }
    std::string token;
    int height = 0;
    int width = 0;
    std::string line;
    while (std::getline(in, line)) {
        if (!line.empty() && line.back() == '\r') {
            line.pop_back();
        }
        std::istringstream iss(line);
        iss >> token;
        if (token == "height") {
            iss >> height;
        } else if (token == "width") {
            iss >> width;
        } else if (token == "map") {
            break;
        }
    }
    if (height <= 0 || width <= 0) {
        throw std::runtime_error("Invalid MovingAI map header in: " + filepath);
    }
    std::vector<std::string> rows;
    rows.reserve(static_cast<size_t>(height));
    while (static_cast<int>(rows.size()) < height && std::getline(in, line)) {
        if (!line.empty() && line.back() == '\r') {
            line.pop_back();
        }
        if (static_cast<int>(line.size()) != width) {
            throw std::runtime_error("Row width mismatch in MovingAI map: " + filepath);
        }
        rows.push_back(std::move(line));
    }
    if (static_cast<int>(rows.size()) != height) {
        throw std::runtime_error("Unexpected EOF reading MovingAI map: " + filepath);
    }
    return from_ascii(rows);
}

std::string Grid::to_ascii() const {
    std::string out;
    out.reserve(static_cast<size_t>(rows_) * static_cast<size_t>(cols_ + 1));
    for (int r = 0; r < rows_; ++r) {
        for (int c = 0; c < cols_; ++c) {
            out.push_back(is_obstacle(r, c) ? '#' : '.');
        }
        out.push_back('\n');
    }
    return out;
}

void Grid::save_movingai_map(const std::string& filepath) const {
    std::ofstream out(filepath, std::ios::trunc);
    if (!out) {
        throw std::runtime_error("Failed to open MovingAI map for writing: " + filepath);
    }
    out << "type octile\n"
        << "height " << rows_ << '\n'
        << "width " << cols_ << '\n'
        << "map\n";
    for (int r = 0; r < rows_; ++r) {
        for (int c = 0; c < cols_; ++c) {
            out.put(is_obstacle(r, c) ? '@' : '.');
        }
        out.put('\n');
    }
}

Grid generate_open_room(int rows, int cols, int obstacle_blocks, uint32_t seed) {
    Grid g(rows, cols, 0);
    // Align obstacles on 2x2 mega-cell boundaries so classic STC can achieve 100% on reachable space.
    const int mr_max = rows / 2;
    const int mc_max = cols / 2;
    if (obstacle_blocks <= 0 || mr_max < 4 || mc_max < 4) {
        return g;
    }

    std::mt19937 rng(seed);
    std::uniform_int_distribution<int> mr_dist(1, mr_max - 2);
    std::uniform_int_distribution<int> mc_dist(1, mc_max - 2);
    std::uniform_int_distribution<int> sz_dist(1, 2);

    int placed = 0;
    int attempts = 0;
    while (placed < obstacle_blocks && attempts < obstacle_blocks * 20) {
        ++attempts;
        const int mr = mr_dist(rng);
        const int mc = mc_dist(rng);
        const int h = sz_dist(rng);
        const int w = sz_dist(rng);
        if (mr + h >= mr_max - 1 || mc + w >= mc_max - 1) {
            continue;
        }
        // Keep a 1-mega-cell buffer around existing obstacles to avoid isolating corners.
        bool clear = true;
        for (int rr = mr - 1; rr <= mr + h && clear; ++rr) {
            for (int cc = mc - 1; cc <= mc + w && clear; ++cc) {
                if (g.is_obstacle(rr * 2, cc * 2)) {
                    clear = false;
                }
            }
        }
        if (!clear) {
            continue;
        }
        carve_rect(g, mr * 2, mc * 2, (mr + h) * 2 - 1, (mc + w) * 2 - 1, true);
        ++placed;
    }
    return g;
}

Grid generate_multi_room(int rows, int cols, int room_grid, int door_width, uint32_t seed) {
    Grid g(rows, cols, 0);
    if (room_grid < 2 || rows < 8 || cols < 8) {
        return g;
    }
    // Use 2-cell-thick walls aligned to 2x2 mega-cells when door_width is even.
    const int wall_thick = (door_width >= 2) ? 2 : 1;
    std::mt19937 rng(seed);

    std::vector<int> r_walls;
    std::vector<int> c_walls;
    for (int i = 1; i < room_grid; ++i) {
        int wr = (i * rows) / room_grid;
        int wc = (i * cols) / room_grid;
        if (wall_thick == 2) {
            wr = (wr / 2) * 2;
            wc = (wc / 2) * 2;
        }
        r_walls.push_back(wr);
        c_walls.push_back(wc);
    }

    for (int wr : r_walls) {
        carve_rect(g, wr, 0, wr + wall_thick - 1, cols - 1, true);
    }
    for (int wc : c_walls) {
        carve_rect(g, 0, wc, rows - 1, wc + wall_thick - 1, true);
    }

    // Punch doorways between adjacent rooms.
    std::vector<int> r_bounds = {0};
    for (int wr : r_walls) {
        r_bounds.push_back(wr);
    }
    r_bounds.push_back(rows);

    std::vector<int> c_bounds = {0};
    for (int wc : c_walls) {
        c_bounds.push_back(wc);
    }
    c_bounds.push_back(cols);

    for (size_t ri = 0; ri < r_walls.size(); ++ri) {
        const int wr = r_walls[ri];
        for (size_t ci = 0; ci + 1 < c_bounds.size(); ++ci) {
            int start_c = c_bounds[ci] + (ci == 0 ? 0 : wall_thick);
            int end_c = c_bounds[ci + 1] - door_width;
            if (end_c < start_c) {
                continue;
            }
            if (wall_thick == 2) {
                start_c = ((start_c + 1) / 2) * 2;
                end_c = (end_c / 2) * 2;
            }
            if (end_c >= start_c) {
                std::uniform_int_distribution<int> dist(0, (wall_thick == 2) ? (end_c - start_c) / 2 : (end_c - start_c));
                const int dc = start_c + dist(rng) * (wall_thick == 2 ? 2 : 1);
                carve_rect(g, wr, dc, wr + wall_thick - 1, dc + door_width - 1, false);
            }
        }
    }
    for (size_t ci = 0; ci < c_walls.size(); ++ci) {
        const int wc = c_walls[ci];
        for (size_t ri = 0; ri + 1 < r_bounds.size(); ++ri) {
            int start_r = r_bounds[ri] + (ri == 0 ? 0 : wall_thick);
            int end_r = r_bounds[ri + 1] - door_width;
            if (end_r < start_r) {
                continue;
            }
            if (wall_thick == 2) {
                start_r = ((start_r + 1) / 2) * 2;
                end_r = (end_r / 2) * 2;
            }
            if (end_r >= start_r) {
                std::uniform_int_distribution<int> dist(0, (wall_thick == 2) ? (end_r - start_r) / 2 : (end_r - start_r));
                const int dr = start_r + dist(rng) * (wall_thick == 2 ? 2 : 1);
                carve_rect(g, dr, wc, dr + door_width - 1, wc + wall_thick - 1, false);
            }
        }
    }
    return g;
}

Grid generate_maze_map(int rows, int cols, int corridor_width, double braid_prob, uint32_t seed) {
    if (corridor_width < 1) {
        corridor_width = 1;
    }
    // Each logical maze cell occupies corridor_width cells, separated by corridor_width walls
    // when corridor_width == 2 (keeping all corridors and walls aligned to 2x2 mega-cells).
    const int pitch = 2 * corridor_width;
    const int mr = std::max(1, rows / pitch);
    const int mc = std::max(1, cols / pitch);

    Grid g(rows, cols, 1);
    std::vector<uint8_t> vis(static_cast<size_t>(mr) * static_cast<size_t>(mc), 0);
    auto idx = [mc](int r, int c) { return static_cast<size_t>(r) * static_cast<size_t>(mc) + static_cast<size_t>(c); };

    auto open_node = [&](int r, int c) {
        carve_rect(g, r * pitch, c * pitch, r * pitch + corridor_width - 1, c * pitch + corridor_width - 1, false);
    };
    auto open_passage = [&](int r0, int c0, int r1, int c1) {
        const int wr = std::min(r0, r1) * pitch + (r0 != r1 ? corridor_width : 0);
        const int wc = std::min(c0, c1) * pitch + (c0 != c1 ? corridor_width : 0);
        carve_rect(g, wr, wc, wr + corridor_width - 1, wc + corridor_width - 1, false);
    };

    std::mt19937 rng(seed);
    std::vector<Cell> st;
    vis[idx(0, 0)] = 1;
    open_node(0, 0);
    st.push_back(Cell{0, 0});

    while (!st.empty()) {
        const Cell cur = st.back();
        std::array<int, 4> dirs = {0, 1, 2, 3};
        std::shuffle(dirs.begin(), dirs.end(), rng);
        bool moved = false;
        for (int d : dirs) {
            const int nr = cur.r + kDr[d];
            const int nc = cur.c + kDc[d];
            if (nr < 0 || nr >= mr || nc < 0 || nc >= mc || vis[idx(nr, nc)]) {
                continue;
            }
            vis[idx(nr, nc)] = 1;
            open_node(nr, nc);
            open_passage(cur.r, cur.c, nr, nc);
            st.push_back(Cell{nr, nc});
            moved = true;
            break;
        }
        if (!moved) {
            st.pop_back();
        }
    }

    if (braid_prob > 0.0) {
        std::uniform_real_distribution<double> u(0.0, 1.0);
        for (int r = 0; r < mr; ++r) {
            for (int c = 0; c < mc; ++c) {
                if (r + 1 < mr && u(rng) < braid_prob) {
                    open_passage(r, c, r + 1, c);
                }
                if (c + 1 < mc && u(rng) < braid_prob) {
                    open_passage(r, c, r, c + 1);
                }
            }
        }
    }

    return g;
}

Grid generate_partial_obstacle_room(int rows, int cols, int num_thin_obstacles, uint32_t seed) {
    Grid g(rows, cols, 0);
    if (rows < 6 || cols < 6 || num_thin_obstacles <= 0) {
        return g;
    }
    std::mt19937 rng(seed);
    std::uniform_int_distribution<int> r_dist(2, rows - 3);
    std::uniform_int_distribution<int> c_dist(2, cols - 3);
    std::uniform_int_distribution<int> len_dist(1, std::max(1, std::min(rows, cols) / 6));
    std::uniform_int_distribution<int> horiz_dist(0, 1);

    for (int i = 0; i < num_thin_obstacles; ++i) {
        const int r = r_dist(rng);
        const int c = c_dist(rng);
        const int len = len_dist(rng);
        if (horiz_dist(rng)) {
            carve_rect(g, r, c, r, std::min(cols - 2, c + len - 1), true);
        } else {
            carve_rect(g, r, c, std::min(rows - 2, r + len - 1), c, true);
        }
    }
    // Guarantee start mega-cell (0,0) is completely free.
    carve_rect(g, 0, 0, 1, 1, false);
    return g;
}

Grid generate_office_floorplan(int rows, int cols) {
    Grid g(rows, cols, 0);
    if (rows < 16 || cols < 16) {
        return g;
    }
    // Perimeter walls (1-cell thick)
    carve_rect(g, 0, 0, 0, cols - 1, true);
    carve_rect(g, rows - 1, 0, rows - 1, cols - 1, true);
    carve_rect(g, 0, 0, rows - 1, 0, true);
    carve_rect(g, 0, cols - 1, rows - 1, cols - 1, true);

    // Central horizontal hallway spanning ~18% of height
    const int hall_top = (rows * 41) / 100;
    const int hall_bot = (rows * 59) / 100;
    carve_rect(g, hall_top, 1, hall_top, cols - 2, true);
    carve_rect(g, hall_bot, 1, hall_bot, cols - 2, true);

    // Vertical partitions dividing top row (4 offices) and bottom row (3 rooms incl. meeting room)
    const int door_w = std::max(2, cols / 18);
    for (int i = 1; i < 4; ++i) {
        const int wc = (cols * i) / 4;
        carve_rect(g, 1, wc, hall_top - 1, wc, true);
        // Desk block inside each upper office
        const int d_r0 = hall_top / 3;
        const int d_c0 = ((cols * (i - 1)) / 4) + std::max(3, cols / 16);
        const int d_h = std::max(2, hall_top / 6);
        const int d_w = std::max(2, cols / 14);
        if (d_c0 + d_w < wc - 1 && d_r0 + d_h < hall_top - 2) {
            carve_rect(g, d_r0, d_c0, d_r0 + d_h - 1, d_c0 + d_w - 1, true);
        }
    }
    // Doorways from upper offices into central hallway
    for (int i = 0; i < 4; ++i) {
        const int room_mid = (cols * (2 * i + 1)) / 8;
        carve_rect(g, hall_top, room_mid - door_w / 2, hall_top, room_mid - door_w / 2 + door_w - 1, false);
    }

    // Last upper office desk
    {
        const int d_r0 = hall_top / 3;
        const int d_c0 = (cols * 3) / 4 + std::max(3, cols / 16);
        const int d_h = std::max(2, hall_top / 6);
        const int d_w = std::max(2, cols / 14);
        if (d_c0 + d_w < cols - 2 && d_r0 + d_h < hall_top - 2) {
            carve_rect(g, d_r0, d_c0, d_r0 + d_h - 1, d_c0 + d_w - 1, true);
        }
    }

    // Lower rooms: large conference room on left (0..50%), two offices on right (50..75%, 75..100%)
    const int lw1 = cols / 2;
    const int lw2 = (cols * 3) / 4;
    carve_rect(g, hall_bot + 1, lw1, rows - 2, lw1, true);
    carve_rect(g, hall_bot + 1, lw2, rows - 2, lw2, true);
    // Doors to lower rooms
    carve_rect(g, hall_bot, lw1 / 2 - door_w / 2, hall_bot, lw1 / 2 - door_w / 2 + door_w - 1, false);
    carve_rect(g, hall_bot, (lw1 + lw2) / 2 - door_w / 2, hall_bot, (lw1 + lw2) / 2 - door_w / 2 + door_w - 1, false);
    carve_rect(g, hall_bot, (lw2 + cols) / 2 - door_w / 2, hall_bot, (lw2 + cols) / 2 - door_w / 2 + door_w - 1, false);

    // Conference table in lower-left room
    const int ct_r0 = hall_bot + (rows - hall_bot) / 3;
    const int ct_r1 = hall_bot + ((rows - hall_bot) * 2) / 3;
    const int ct_c0 = lw1 / 4;
    const int ct_c1 = (lw1 * 3) / 4;
    if (ct_r1 < rows - 3 && ct_c1 < lw1 - 3 && ct_r1 > ct_r0 && ct_c1 > ct_c0) {
        carve_rect(g, ct_r0, ct_c0, ct_r1, ct_c1, true);
    }

    // Two hallway pillars aligned away from doorways
    const int pr = (hall_top + hall_bot) / 2;
    if (hall_bot - hall_top >= 6) {
        carve_rect(g, pr, cols / 3, pr, cols / 3, true);
        carve_rect(g, pr, (cols * 2) / 3, pr, (cols * 2) / 3, true);
    }
    return g;
}

Grid downsample_grid(const Grid& src, int target_rows, int target_cols, double obs_fraction_threshold) {
    if (target_rows <= 0 || target_cols <= 0) {
        throw std::invalid_argument("downsample_grid target dimensions must be positive");
    }
    Grid out(target_rows, target_cols, 0);
    for (int tr = 0; tr < target_rows; ++tr) {
        const int sr0 = (tr * src.rows()) / target_rows;
        const int sr1 = std::max(sr0 + 1, ((tr + 1) * src.rows()) / target_rows);
        for (int tc = 0; tc < target_cols; ++tc) {
            const int sc0 = (tc * src.cols()) / target_cols;
            const int sc1 = std::max(sc0 + 1, ((tc + 1) * src.cols()) / target_cols);
            int total = 0;
            int blocked = 0;
            for (int r = sr0; r < std::min(sr1, src.rows()); ++r) {
                for (int c = sc0; c < std::min(sc1, src.cols()); ++c) {
                    ++total;
                    if (src.is_obstacle(r, c)) {
                        ++blocked;
                    }
                }
            }
            const double frac = (total > 0) ? (static_cast<double>(blocked) / static_cast<double>(total)) : 1.0;
            out.set_obstacle(tr, tc, frac >= obs_fraction_threshold && blocked > 0);
        }
    }
    return out;
}

Cell find_largest_free_mega_start(const Grid& grid) {
    const int mr_max = grid.rows() / 2;
    const int mc_max = grid.cols() / 2;
    if (mr_max <= 0 || mc_max <= 0) {
        return grid.find_first_free();
    }
    const size_t total = static_cast<size_t>(mr_max) * static_cast<size_t>(mc_max);
    auto midx = [mc_max](int mr, int mc) {
        return static_cast<size_t>(mr) * static_cast<size_t>(mc_max) + static_cast<size_t>(mc);
    };
    std::vector<uint8_t> mfree(total, 0);
    for (int mr = 0; mr < mr_max; ++mr) {
        for (int mc = 0; mc < mc_max; ++mc) {
            if (grid.is_free(mr * 2, mc * 2) && grid.is_free(mr * 2, mc * 2 + 1) &&
                grid.is_free(mr * 2 + 1, mc * 2) && grid.is_free(mr * 2 + 1, mc * 2 + 1)) {
                mfree[midx(mr, mc)] = 1;
            }
        }
    }
    std::vector<uint8_t> vis(total, 0);
    size_t best_size = 0;
    Cell best_start{0, 0};
    for (int mr = 0; mr < mr_max; ++mr) {
        for (int mc = 0; mc < mc_max; ++mc) {
            const size_t sidx = midx(mr, mc);
            if (!mfree[sidx] || vis[sidx]) continue;
            size_t comp_size = 0;
            std::queue<Cell> q;
            vis[sidx] = 1;
            q.push(Cell{mr, mc});
            while (!q.empty()) {
                const Cell cur = q.front();
                q.pop();
                ++comp_size;
                for (int d = 0; d < 4; ++d) {
                    const int nmr = cur.r + kDr[d];
                    const int nmc = cur.c + kDc[d];
                    if (nmr < 0 || nmr >= mr_max || nmc < 0 || nmc >= mc_max) continue;
                    const size_t nidx = midx(nmr, nmc);
                    if (!mfree[nidx] || vis[nidx]) continue;
                    vis[nidx] = 1;
                    q.push(Cell{nmr, nmc});
                }
            }
            if (comp_size > best_size) {
                best_size = comp_size;
                best_start = Cell{mr * 2, mc * 2};
            }
        }
    }
    if (best_size == 0) {
        return grid.find_first_free();
    }
    return best_start;
}

} // namespace ccpp

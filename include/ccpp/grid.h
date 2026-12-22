#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace ccpp {

struct Cell {
    int r = 0;
    int c = 0;

    bool operator==(const Cell& other) const noexcept {
        return r == other.r && c == other.c;
    }
    bool operator!=(const Cell& other) const noexcept {
        return !(*this == other);
    }
    bool operator<(const Cell& other) const noexcept {
        return (r != other.r) ? (r < other.r) : (c < other.c);
    }
};

enum Direction : uint8_t {
    DIR_N = 0,
    DIR_E = 1,
    DIR_S = 2,
    DIR_W = 3
};

constexpr std::array<int, 4> kDr = {-1, 0, 1, 0};
constexpr std::array<int, 4> kDc = {0, 1, 0, -1};

constexpr uint8_t kDirBit[4] = {1u << 0, 1u << 1, 1u << 2, 1u << 3};

inline Direction opposite_dir(Direction d) noexcept {
    return static_cast<Direction>((static_cast<uint8_t>(d) + 2u) & 3u);
}

class Grid {
public:
    Grid() = default;
    Grid(int rows, int cols, uint8_t fill_obstacle = 0);

    int rows() const noexcept { return rows_; }
    int cols() const noexcept { return cols_; }
    size_t cell_count() const noexcept { return cells_.size(); }

    bool in_bounds(int r, int c) const noexcept {
        return r >= 0 && r < rows_ && c >= 0 && c < cols_;
    }
    bool in_bounds(const Cell& p) const noexcept { return in_bounds(p.r, p.c); }

    bool is_obstacle(int r, int c) const noexcept {
        return !in_bounds(r, c) || cells_[index(r, c)] != 0;
    }
    bool is_obstacle(const Cell& p) const noexcept { return is_obstacle(p.r, p.c); }

    bool is_free(int r, int c) const noexcept {
        return in_bounds(r, c) && cells_[index(r, c)] == 0;
    }
    bool is_free(const Cell& p) const noexcept { return is_free(p.r, p.c); }

    void set_obstacle(int r, int c, bool blocked);
    void set_obstacle(const Cell& p, bool blocked) { set_obstacle(p.r, p.c, blocked); }

    size_t index(int r, int c) const noexcept {
        return static_cast<size_t>(r) * static_cast<size_t>(cols_) + static_cast<size_t>(c);
    }
    size_t index(const Cell& p) const noexcept { return index(p.r, p.c); }

    size_t free_count() const noexcept;
    std::vector<Cell> neighbors4(const Cell& p) const;

    // Count free cells reachable from start via 4-connected free moves.
    size_t reachable_free_count(const Cell& start) const;
    std::vector<uint8_t> reachable_mask(const Cell& start) const;

    // Pick first free cell (row-major), useful for deterministic benchmarks.
    Cell find_first_free() const;

    // Parse ASCII grid where '#', '@', 'O', 'T', 'W' are obstacles and others are free.
    static Grid from_ascii(const std::vector<std::string>& lines);

    // Load / save a MovingAI .map file (type / height / width / map header).
    static Grid load_movingai_map(const std::string& filepath);
    void save_movingai_map(const std::string& filepath) const;

    std::string to_ascii() const;

private:
    int rows_ = 0;
    int cols_ = 0;
    std::vector<uint8_t> cells_; // 0 = free, 1 = obstacle
};

// Deterministic seeded benchmark map generators.
Grid generate_open_room(int rows, int cols, int obstacle_blocks = 0, uint32_t seed = 42);
Grid generate_multi_room(int rows, int cols, int room_grid = 2, int door_width = 2, uint32_t seed = 42);
Grid generate_maze_map(int rows, int cols, int corridor_width = 2, double braid_prob = 0.0, uint32_t seed = 42);

// Generate a room map with thin 1-cell obstacles to expose partial 2x2 mega-cell omission in STC.
Grid generate_partial_obstacle_room(int rows, int cols, int num_thin_obstacles = 6, uint32_t seed = 42);

// Generate a realistic office floorplan (corridor, rooms, doorways, furniture/pillars).
Grid generate_office_floorplan(int rows, int cols);

// Downsample a fine grid to (target_rows x target_cols) by pooling each source block.
// A downsampled cell is marked obstacle if its fraction of blocked source cells >= obs_fraction_threshold.
//   threshold <= 0.01 -> conservative (any obstacle blocks the cell)
//   threshold == 0.50 -> majority vote
Grid downsample_grid(const Grid& src, int target_rows, int target_cols, double obs_fraction_threshold = 0.50);

// Pick the top-left (NW) fine cell of the first free 2x2 mega-cell belonging to the
// largest connected component of free mega-cells (for fair MovingAI / floorplan benchmarking).
Cell find_largest_free_mega_start(const Grid& grid);

} // namespace ccpp

# AdvancedAlgo_Topic6_CCPP

Bài tập lớn môn Giải thuật Nâng cao (CO5115) — Chủ đề 6: Grid-based Complete Coverage Path Planning (`STC`, `Wavefront`, `BA*`, và giảm số lần quay).

> **Lưu ý phân biệt bài tập:** Google Drive `TuanN-testing` và Colab được ghim từ `03/12/2026` trong nhóm Zalo là của bài **`Address Segmentation` (`Group_04`)**, không phải bộ test của Chủ đề 6 (`CCPP`). Repository này sử dụng trực tiếp bộ benchmark chuẩn **MovingAI** (`room` & `maze`) + sơ đồ mặt bằng văn phòng (`floorplan_office_*.map`) + bộ bản đồ tổng hợp căn lưới `2×2`.

## Cấu trúc nhánh `feat/stc`
- `include/ccpp/grid.h`, `src/grid.cpp`: Mô hình lưới 4 hướng, đọc/ghi bản đồ MovingAI `.map`, downsampling (`downsample_grid`), `generate_office_floorplan`, `find_largest_free_mega_start`, và bộ sinh bản đồ có seed cố định.
- `include/ccpp/metrics.h`, `src/metrics.cpp`: Đánh giá metric chuẩn (`coverage_pct`, `reachable_coverage_pct`, `path_length`, `turn_count`, `uturn_count`, `overlap_visits`, `energy_cost`, `invalid_moves`, `runtime_ms`, `nodes_expanded`, `peak_memory_bytes`) và xuất CSV.
- `include/ccpp/stc.h`, `src/stc.cpp`: **STC** cổ điển không đệ quy, hỗ trợ `CCW`/`CW`, 5 chiến lược cây khung, profiling từng pha, thống kê partial mega-cell và định lý đếm số lần quay cục bộ $O(1)$.
- `include/ccpp/stc_opt.h`, `src/stc_opt.cpp`: **STC-Opt** (ý tưởng TMSTC\*, RA-L 2023) dùng multi-init + hoán đổi cạnh chu trình cơ bản $O(1)$ delta, kèm bộ giải chính xác nhánh-cận `solve_exact_min_turns_stc`.
- `maps/`: 6 bản đồ gốc từ MovingAI (`maps/movingai/`) + 2 sơ đồ mặt bằng văn phòng (`floorplan_office_64.map`, `floorplan_office_128.map`).
- `tests/test_grid_metrics.cpp`, `tests/test_stc.cpp`: Unit test lõi (luôn bật `assert` kể cả ở Release).
- `experiments/bench_stc.cpp`: Chạy benchmark 53 bản đồ (`30` lượt timing/bản đồ), ablation trên tuning seed `{7}`, scaling `16×16 → 512×512`, profiling, partial omission và optimality gap.
- `scripts/plot_stc_results.py`: Kiểm định Wilcoxon, hồi quy log–log và sinh 5 đồ thị trong `results/figures/`.
- `report/02_stc.md`: Bản nháp đầy đủ phần báo cáo STC + kịch bản trình bày video 4.5 phút.

## Build, kiểm thử & tái lập toàn bộ kết quả

```powershell
cmake -S . -B build -G "MinGW Makefiles" -DCMAKE_BUILD_TYPE=Release
cmake --build build -j4
ctest --test-dir build --output-on-failure
.\build\bench_stc.exe results maps
python scripts/plot_stc_results.py results
```

Trên Linux/macOS:

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j4
ctest --test-dir build --output-on-failure
./build/bench_stc results maps
python3 scripts/plot_stc_results.py results
```

## Kết quả sinh ra (`results/`)
- `stc_metrics.csv`, `stc_diagnostics.csv` (265 dòng: 53 bản đồ × 5 thuật toán, kèm median/IQR)
- `stc_profiling.csv` (profiling từng pha `16×16 → 512×512`)
- `stc_scaling.csv` (scaling $O(N)$ `16×16 → 512×512`, 30 reps)
- `stc_partial_omission.csv` (phân tích ô tự do bị bỏ sót do partial mega-cell)
- `stc_ablation.csv` (độ nhạy `max_passes`, `multi_init` vs `dfs_only`, `CCW` vs `CW` trên `seed=7`)
- `stc_optimality_gap.csv` (đối chiếu OPT toàn cục nhánh-cận trên 8 instance nhỏ)
- `stc_demo_paths.json` & `figures/fig1..fig5.png`

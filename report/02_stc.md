# 2. Thuật toán Spanning Tree Coverage (STC) & Tối ưu cây khung giảm số lần quay (STC-Opt)

> **Lưu ý liêm chính học thuật (CO5115):** Đây là bản nháp kỹ thuật phục vụ phần **STC** trong BTL Chủ đề 6 (`AdvancedAlgo_Topic6_CCPP`). Theo quy định đề cương CO5115 (và thông báo trong nhóm ngày `20/12/2026`), bạn cần **tự đọc hiểu, rà soát, chỉnh sửa bằng lời văn của mình** và **khai báo trung thực mức độ sử dụng AI** tại Phụ lục ở cuối báo cáo tổng hợp của nhóm.

---

## 2.0. Phân định nguồn dữ liệu giữa GitHub & Google Drive nhóm

Trước khi chạy thực nghiệm, đã kiểm chứng toàn bộ tài nguyên công bố trong nhóm `[HK261 - GTNC]`:
- **GitHub `AdvancedAlgo_Topic6_CCPP` (nhánh `main`):** skeleton C++17 cho **BTL Chủ đề 6 (`STC`, `Wavefront`, `BA*`)** — chưa có map/test case riêng do nhóm đăng lên.
- **Google Drive `TuanN-testing` (`16y1bCSy3UhEU7n2b6XyEWfjY1HZKyrbM`) & Google Colab (`1eUoChBXjqgGjafC9VaZThB41wG-oNQW9`):** 100% dành cho **bài `Address Segmentation` (`Group_04`)**, gồm `PUBLIC_lists/`, `PRIVATE_scale/`, `Group_04.ipynb`, `HUONG_DAN.md`, `README_solution.md` — **không chứa dữ liệu của Chủ đề 6 (`CCPP/STC`)**.
- **Bộ benchmark chuẩn của phần `STC`:** tuân thủ đúng trang 6 đề bài `Advanced_Algorithms_De_tai_BTL_VI.pdf` và tin ghim của Nhi (`08/12/2026`), gồm:
  1. **Bản đồ chuẩn `MovingAI`** (`room`: `8room_000`, `16room_000`, `32room_000`; `maze`: `maze512-2-0`, `maze512-4-0`, `maze512-8-0` tải từ `movingai.com/benchmarks/`).
  2. **Sơ đồ mặt bằng văn phòng thực tế** (`floorplan_office_64`, `floorplan_office_128`, lưu định dạng MovingAI `.map` trong `maps/`).
  3. **Bản đồ tổng hợp căn lưới `2×2`** (`open_room`, `multi_room`, `maze_braid`, `16×16` → `128×128`), **tách riêng tập tuning (`seed = 7`) và tập báo cáo (`seed ∈ {42, 101, 2026}`)**.

---

## 2.1. Định nghĩa hình thức & mô hình lưới thô 2×2

Cho bản đồ lưới mịn $G = (V, E)$ kích thước $R \times C$ với tập ô tự do $F \subseteq V$ ($N = |V| = RC$, $n = |F|$), robot kích thước $1 \times 1$ di chuyển 4 hướng $\{N, E, S, W\}$ từ ô xuất phát $s \in F$.

- **Mục tiêu:** tìm đường đi liên tiếp $P = (p_0, p_1, \dots, p_L)$ ($p_0 = s$, $p_t \in F$, $\|p_t - p_{t-1}\|_1 = 1$) sao cho độ phủ $| \{p_t\} | / |F|$ đạt cao nhất, giảm thiểu độ dài $L$, chồng lấp (overlap) và **số lần quay $90^\circ$** (chi phí năng lượng proxy $E = L + \lambda \cdot \text{Turns}$).
- **Độ khó:** bài toán phủ tối ưu tổng quát (lawn mowing / grid milling) là **NP-hard** (Arkin, Fekete & Mitchell, *Computational Geometry* 2000), thông qua phép quy dẫn từ bài toán chu trình Hamilton trên đồ thị lưới có lỗ.

**Spanning Tree Coverage (STC)** (Gabriely & Rimon, *AMAI* 2001) gom mỗi khối $2 \times 2$ ô mịn thành một **mega-cell** $M_{i,j} = \{NW=(2i,2j), NE=(2i,2j+1), SW=(2i+1,2j), SE=(2i+1,2j+1)\}$ với $0 \le i < \lfloor R/2 \rfloor$, $0 \le j < \lfloor C/2 \rfloor$:
- **Free mega-cell ($V_{\text{free}}$):** cả 4 ô con đều tự do.
- **Partial mega-cell ($V_{\text{part}}$):** chứa 1–3 ô vật cản; STC cổ điển **bỏ qua hoàn toàn** (cả hàng/cột dư nếu $R, C$ lẻ).
- **Obstacle mega-cell:** cả 4 ô con đều bị chiếm.

Gọi $G_c = (V_c, E_c)$ là thành phần liên thông 4 hướng gồm các free mega-cell đạt tới được từ mega-cell chứa $s$, với $K = |V_c| \le N/4$.

---

## 2.2. Mã giả & cài đặt lõi (`src/stc.cpp`, `src/stc_opt.cpp`)

### Bảng chuyển tiếp biên cục bộ $O(1)$ (chế độ `CCW` — giữ cây bên trái)

| Ô con hiện tại trong $M$ | Nếu có cạnh cây về phía... | Bước sang ô con mega-cell lân cận | Ngược lại ở lại $M$, đi tới |
| :--- | :--- | :--- | :--- |
| `NW` `(0,0)` | `W` | `M_W.NE` `(0,1)` | `SW` `(1,0)` |
| `SW` `(1,0)` | `S` | `M_S.NW` `(0,0)` | `SE` `(1,1)` |
| `SE` `(1,1)` | `E` | `M_E.SW` `(1,0)` | `NE` `(0,1)` |
| `NE` `(0,1)` | `N` | `M_N.SE` `(1,1)` | `NW` `(0,0)` |

*(Chế độ `CW` là phép đối xứng gương qua việc đảo chiều chu trình nội bộ và cạnh kiểm tra; unit test đã kiểm chứng bất biến `Turns(CCW) == Turns(CW)`.)*

```text
Thuật toán STC(Grid G, Cell start, strategy):
    Cg ← BuildCoarseGrid(G, start)           // Phân loại 2×2 mega-cell, đếm ô bị bỏ sót
    if start không hợp lệ hoặc Cg[start] không phải free mega-cell:
        trả về thất bại (báo rõ lý do)
    T ← BuildSpanningTree(Cg, strategy)      // DFS/BFS/Biased lặp (không đệ quy)
    P ← TraceHamiltonianCycle(T, start)      // Đúng 4·|V_c| bước cục bộ O(1)
    trả về P, StcStats, StcProfile
```

Cài đặt hỗ trợ 5 chiến lược cây khung (`DFS`, `BFS`, `HORIZONTAL_BIAS`, `VERTICAL_BIAS`, `AUTO_STRAIGHT`) và phần mở rộng **`STC-Opt`** (lấy cảm hứng từ **TMSTC\*** — Lu et al., *RA-L* 2023): multi-init trên 5 cây khung định hướng + tìm kiếm cục bộ hoán đổi cạnh trên chu trình cơ bản (fundamental-cycle edge swap).

---

## 2.3. Phân tích lý thuyết: tính đúng, điểm yếu & độ phức tạp

### Định lý 1 (Phủ đúng một lần trên $V_c$)
Với mọi $G_c$ liên thông có $K \ge 1$ free mega-cell và cây khung $T$:
1. **Tính hợp lệ:** mọi bước dịch chuyển cách nhau Manhattan = 1 và chỉ đi trong $V_c$ → `invalid_moves = 0`.
2. **Bất biến không cắt cạnh cây:** robot luôn bám sát biên trái của đồ thị phẳng không chu trình $T$.
3. **Phủ đơn (Hamiltonian):** mỗi cạnh cây $e \in E_T$ được đi song song đúng 2 phía trên 2 cặp ô con rời nhau; chu trình đóng có đúng $4K$ ô con phân biệt → **coverage = 100% trên $V_c$, overlap = 0%** (bước thứ $4K$ quay về `start` chỉ đóng vòng Hamilton).
4. **Đảm bảo & dừng:** **complete & single-visit optimal** trên tập ô thô $V_c$, **không complete** trên tập ô mịn $F$ khi xuất hiện partial mega-cell. Dừng chính xác sau $4K$ bước.

### Định lý 2 (Công thức cục bộ $O(1)$ cho số lần quay)
Với bitmask cạnh cây $(N_M, E_M, S_M, W_M) \in \{0,1\}^4$ tại mỗi mega-cell $M \in V_c$, số lần quay $90^\circ$ trên 4 ô con của $M$ là:
$$\text{Turns}(M) = [N_M = W_M] + [W_M = S_M] + [S_M = E_M] + [E_M = N_M]$$
$$\text{Turns}(T) = \sum_{M \in V_c} \text{Turns}(M)$$
- Đỉnh bậc 2 thẳng (`N+S` hoặc `E+W`): **0 lần quay** (`straight_pass_nodes`).
- Đỉnh lá (bậc 1), khúc cua (bậc 2 vuông góc), ngã ba (bậc 3): **2 lần quay**.
- Đỉnh ngã tư (bậc 4): **4 lần quay**.

**Hệ quả:** mọi cây khung $T$ đều cho cùng độ dài đường đi $4K$, nhưng cấu trúc cây quyết định trực tiếp số lần quay. Trong `STC-Opt`, mỗi phép hoán đổi $T' = (T \cup \{e^+\}) \setminus \{e^-\}$ chỉ thay đổi bitmask của tối đa 4 đỉnh đầu mút nên tính chính xác $\Delta\text{Turns}$ trong **$O(1)$**. Định lý đã được kiểm chứng khớp **100% (`formula_turns == actual_turns`) trên 265/265 lượt chạy**.

### Độ phức tạp thời gian & bộ nhớ
- **`STC` cổ điển:** dựng lưới thô $O(N)$, dựng cây khung lặp $O(|V_c| + |E_c|) = O(N)$, lần chu trình biên $O(4K) = O(N)$ → **$\Theta(N)$ thời gian và $\Theta(N)$ bộ nhớ**.
- **`STC-Opt`:** mỗi pass duyệt tối đa $|E_c| - |E_T| \le K$ cạnh ngoài cây và lần chu trình cơ bản $u \to \text{LCA}(u,v) \to v$; bộ nhớ **$\Theta(N)$** (mảng phẳng `tree_adj`, `parent`, `depth`, `all_edges`).

---

## 2.4. Cấu hình thực nghiệm & kết quả thật

### Phần cứng & công cụ tái lập
- **CPU:** 11th Gen Intel(R) Core(TM) i7-11800H @ 2.30GHz (8C/16T)
- **RAM:** 15.8 GB
- **OS:** Microsoft Windows 11 Home Single Language
- **Toolchain:** `g++ 13.2.0` (MinGW-W64), C++17, `-DCMAKE_BUILD_TYPE=Release`, `-Wall -Wextra -Wpedantic`, `CMake 3.29.2`, `Python 3.13.5` (`matplotlib 3.10.0`, `numpy 2.1.3`, `scipy 1.15.3`).
- **Quy chuẩn:** `30` lượt đo timing/bản đồ cho `STC` (báo cáo median + IQR trong `results/stc_diagnostics.csv`), tách riêng **tuning seed `{7}`** và **reporting seeds `{42, 101, 2026}`**.
- **Kiểm chứng toàn vẹn:** **`invalid_moves = 0`**, **`overlap_visits = 0`**, **`formula_turns == actual_turns`** trên cả **265/265 lượt chạy** (53 bản đồ × 5 thuật toán).

### A. Kết quả trên bản đồ chuẩn MovingAI & sơ đồ mặt bằng thật

> **Lưu ý kỹ thuật về MovingAI:** các file gốc `512×512` của MovingAI có **tường và cửa dày đúng 1 pixel**. Downsampling đa số (`>=50%`) vô tình xóa mất tường ở `maze512-8-0` và `16room_000`; vì vậy bộ benchmark dùng **native crop nguyên bản** (`64×64`, `128×128`) giữ nguyên tường 1 pixel, cộng thêm **downsampling bảo toàn tường (`obs >= 0.01`)** để phản ánh trung thực hạn chế của STC cổ điển.

| Bản đồ | Loại | Ô tự do | Cov (%) | Reachable Cov (%) | Độ dài | STC-DFS (turns) | STC-Opt (turns) | Giảm turns | Runtime DFS (ms) | Runtime Opt (ms) |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `8room_000_crop64` | MovingAI room | 3,239 | 1.11 | 1.13 | 36 | 14 | 12 | **-14.3%** | 0.0185 | 0.026 |
| `16room_000_crop64` | MovingAI room | 3,624 | 5.41 | 5.77 | 196 | 30 | 28 | **-6.7%** | 0.0144 | 0.092 |
| `32room_000_crop64` | MovingAI room | 3,850 | 23.38 | 23.38 | 900 | 62 | 60 | **-3.2%** | 0.0248 | 0.378 |
| `32room_000_consds128` | MovingAI room | 12,250 | 0.29 | 73.47 | 36 | 14 | 12 | **-14.3%** | 0.0503 | 0.178 |
| `maze512-2-0_crop64` | MovingAI maze | 2,672 | 2.54 | 11.68 | 68 | 14 | 14 | 0.0% | 0.0154 | 0.027 |
| `maze512-4-0_crop64` | MovingAI maze | 3,236 | 52.78 | 72.84 | 1,708 | 326 | 280 | **-14.1%** | 0.0425 | 0.211 |
| `maze512-4-0_crop128` | MovingAI maze | 13,014 | 36.51 | 72.51 | 4,752 | 974 | 774 | **-20.5%** | 0.1248 | 1.887 |
| `maze512-8-0_crop64` | MovingAI maze | 3,552 | 70.50 | 86.46 | 2,504 | 488 | 274 | **-43.9%** | 0.0636 | 1.114 |
| `maze512-8-0_crop128` | MovingAI maze | 14,392 | 46.72 | 88.29 | 6,724 | 1,242 | 720 | **-42.0%** | 0.2062 | 4.138 |
| `floorplan_office_64` | Floorplan | 3,380 | 85.68 | 85.68 | 2,896 | 460 | 278 | **-39.6%** | 0.0748 | 1.540 |
| `floorplan_office_128` | Floorplan | 14,501 | 92.24 | 92.24 | 13,376 | 1,106 | 738 | **-33.3%** | 0.3191 | 11.022 |

**Nhận xét cốt lõi:** trên `16room_000_crop64`, vì cửa thông phòng chỉ rộng **1 ô**, `2×2` STC bị kẹt hoàn toàn trong 1 phòng (`5.41%` coverage, `488` ô tự do bị bỏ sót ở partial mega-cell). Đây là bằng chứng thực nghiệm rõ nhất cho điểm yếu của STC cổ điển và lý do cần so sánh với `Wavefront` và `BA*` ở phần tổng hợp nhóm.

![Minh họa đường đi STC-DFS và STC-Opt trên bản đồ MovingAI và sơ đồ mặt bằng](../results/figures/fig1_stc_path_demo.png)

### B. Kiểm định phi tham số (Wilcoxon signed-rank, một phía)

| Tập bản đồ | Cặp so sánh | W / T / L | Giảm turns TB | Giảm turns TV | $W$ | $p$-value |
| :--- | :--- | :---: | ---: | ---: | ---: | ---: |
| **Tất cả (53 map)** | **STC-Opt** vs `STC-DFS` | **49 / 4 / 0** | **20.59%** | 15.38% | 1225.0 | `5.331e-10` |
| **Tất cả (53 map)** | **STC-Opt** vs `STC-BFS` | **42 / 11 / 0** | **19.21%** | 17.48% | 903.0 | `8.224e-09` |
| **Tất cả (53 map)** | **STC-Opt** vs `STC-H-Bias` | **40 / 13 / 0** | **10.29%** | 8.51% | 820.0 | `1.758e-08` |
| **Tất cả (53 map)** | **STC-Opt** vs `STC-Straight` | **31 / 22 / 0** | **4.46%** | 2.35% | 496.0 | `5.724e-07` |
| MovingAI + Floorplan (17) | **STC-Opt** vs `STC-DFS` | **13 / 4 / 0** | **15.06%** | 14.11% | 91.0 | `6.070e-04` |
| Synthetic 2×2 (36) | **STC-Opt** vs `STC-DFS` | **36 / 0 / 0** | **23.20%** | 19.24% | 666.0 | `8.369e-08` |

![So sánh số lần quay chuẩn hóa giữa các biến thể STC](../results/figures/fig2_turn_comparison.png)

### C. Scaling $O(N)$ & profiling từng pha (`results/stc_scaling.csv`, `results/stc_profiling.csv`)

| Kích thước | $N$ | Runtime median (ms) | IQR (ms) | Bộ nhớ đỉnh (B) | `coarse` (ms) | `tree` (ms) | `trace` (ms) |
| :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 16×16 | 256 | 0.0043 | 0.0007 | 2,248 | 0.0004 | 0.0024 | 0.0015 |
| 32×32 | 1,024 | 0.0375 | 0.0007 | 8,968 | 0.0042 | 0.0191 | 0.0142 |
| 64×64 | 4,096 | 0.1007 | 0.0243 | 35,848 | 0.0094 | 0.0506 | 0.0394 |
| 128×128 | 16,384 | 0.3348 | 0.1336 | 143,368 | 0.0153 | 0.1868 | 0.1360 |
| 256×256 | 65,536 | 1.8052 | 0.9063 | 573,448 | 0.1117 | 1.0146 | 0.5798 |
| 512×512 | 262,144 | 8.3277 | 1.0736 | 2,293,768 | 0.5090 | 4.6426 | 3.1362 |

Hồi quy log–log (OLS):
- **Runtime:** $T(N) \propto N^{1.0442}$ ($R^2 = 0.99071$) — khớp lý thuyết $O(N)$.
- **Bộ nhớ:** $M(N) \propto N^{0.9996}$ ($R^2 = 1.00000$) — tuyến tính chính xác.
- **Bottleneck profiling:** với `STC-DFS`, pha **dựng cây khung (`tree_build`)** và **lần chu trình (`path_trace`)** chiếm ~90% tổng thời gian chạy (pha tạo lưới thô < 10%). Với `STC-Opt`, pha **edge-swap local search** chiếm > 90% thời gian (`64×64`: `4.56 ms / 4.95 ms`).

![Scaling log-log O(N) và profiling các pha của STC-DFS](../results/figures/fig3_loglog_scaling.png)

### D. Phân tích ô bị bỏ sót (partial mega-cell)

![Coverage suy giảm theo số partial mega-cell và kết quả MovingAI/Floorplan](../results/figures/fig4_partial_omission.png)

### E. Ablation, độ nhạy `max_passes` & Optimality Gap trên instance nhỏ

Trên **tập tuning riêng (`seed = 7`)**, `multi_init + edge_swap` hội tụ cực nhanh chỉ sau **2–3 vòng `max_passes`** (trên `tune_open_room_64`: `196 → 174` ở pass 1 → `168` ở pass 2 và dừng ở pass 3; `dfs_only` mất tới 52 phép hoán đổi nhưng chỉ xuống `188`).

Kiểm chứng **lời giải tối ưu toàn cục (`OPT`)** bằng nhánh-cận (`solve_exact_min_turns_stc`, chứng minh tối ưu trên cả **8/8** instance nhỏ):

| Instance | Số mega-cell ($V$) | OPT | STC-DFS (gap) | STC-BFS (gap) | STC-Opt (gap) |
| :--- | ---: | ---: | ---: | ---: | ---: |
| `open_2x2` | 4 | 8 | 8 (0.00%) | 8 (0.00%) | **8 (0.00%)** |
| `open_2x3` | 6 | 8 | 8 (0.00%) | 12 (+50.00%) | **8 (0.00%)** |
| `open_3x3` | 9 | 12 | 14 (+16.67%) | 12 (0.00%) | **12 (0.00%)** |
| `obs_3x3_center` | 8 | 10 | 10 (0.00%) | 10 (0.00%) | **10 (0.00%)** |
| `open_3x4` | 12 | 12 | 18 (+50.00%) | 16 (+33.33%) | **12 (0.00%)** |
| `obs_4x4_two_pillars` | 14 | 16 | 20 (+25.00%) | 20 (+25.00%) | **16 (0.00%)** |
| `obs_4x4_u_room` | 14 | 12 | 18 (+50.00%) | 18 (+50.00%) | **12 (0.00%)** |
| `open_4x4` | 16 | 16 | 18 (+12.50%) | 16 (0.00%) | **16 (0.00%)** |

`STC-Opt` đạt **0.00% optimality gap trên 8/8 instance**, trong khi `STC-DFS` và `STC-BFS` bị gap lên tới **+50.00%**.

![Độ nhạy tham số max_passes và optimality gap trên instance nhỏ](../results/figures/fig5_ablation_and_gap.png)

---

## 2.5. Kịch bản trình bày video (~4.5 phút cho phần STC)

1. **0:00–0:45 — Bài toán & mô hình 2×2 mega-cell:** trình bày phân loại `free / partial / obstacle`, giải thích ngắn `fig1` (màu vàng = ô bỏ sót).
2. **0:45–1:45 — Tính đúng & điểm yếu thực tế trên MovingAI:** bảng chuyển tiếp `NW/SW/SE/NE`, kết quả `16room_000_crop64` bị kẹt 1 phòng (`5.41%` coverage) và `floorplan_office_64` (`85.68%`).
3. **1:45–2:45 — Định lý cục bộ $O(1)$ & mở rộng `STC-Opt`:** trình bày $\text{Turns}(M) = [N=W]+[W=S]+[S=E]+[E=N]$ → bậc 2 thẳng = 0 quay, ngã tư = 4 quay → hoán đổi cạnh trên chu trình cơ bản.
4. **2:45–4:00 — Thực nghiệm, Wilcoxon, scaling & optimality gap:** chiếu `fig2`, `fig3`, `fig5` (giảm **20.59%** vs DFS toàn bộ / **43.9%** trên `maze512-8-0` / **39.6%** trên `floorplan_office_64`, $p < 10^{-9}$, **0.00% gap** trên 8/8 instance nhỏ, scaling $O(N)$ tới `512×512`).
5. **4:00–4:30 — Demo chạy test & tái lập:** chạy `ctest --test-dir build --output-on-failure` và `./build/bench_stc results maps`.

## Tài liệu tham khảo
- Gabriely, Y., & Rimon, E. (2001). Spanning-tree based coverage of continuous areas by a mobile robot. *Annals of Mathematics and Artificial Intelligence*, 31(1–4), 77–98.
- Lu, S., et al. (2023). TMSTC*: A path planning algorithm for minimizing turns in multi-robot coverage. *IEEE Robotics and Automation Letters*, 8(8), 5275–5282 (arXiv:2212.02231).
- Arkin, E. M., Fekete, S. P., & Mitchell, J. S. B. (2000). Approximation algorithms for lawn mowing and milling. *Computational Geometry*, 17(1–2), 25–50.
- Sturtevant, N. (2012). Benchmarks for Grid-Based Pathfinding. *IEEE Transactions on Computational Intelligence and AI in Games*, 4(2), 144–148 (`https://movingai.com/benchmarks/grids.html`).

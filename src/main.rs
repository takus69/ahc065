use proconio::input;
use std::collections::VecDeque;
use std::time::Instant;

// AHC065: row-pair horizontal loops + column-pair vertical loops.
//
// 方針:
// - 横移動用: 各 2 行を 1 本の 2xN 閉路にする。合計 N/2 本。
// - 縦移動用: 各 2 列を 1 本の Nx2 閉路にする。合計 N/2 本。
// - 各マスは「横ループ 1 本 + 縦ループ 1 本」のちょうど 2 本に属するため、所属数 <= 2。
// - 現在搬出すべき箱 need について、各ループ上の d=1/-1 を実際の箱移動として BFS し、搬出口まで動かす。
// - d の対応:
//     操作 (m, d) により、belt[x] にいた箱は belt[(x+d) mod L] へ動く。
//   BFS と apply_operation はこの向きで統一している。
//
// stderr の最後に simulator.py 用の JSON を 1 行だけ出す。

const N_FIXED: usize = 20;
const MAX_T: usize = 100_000;
const INF: usize = 1_000_000_000;
const ROUTE_EXTRA_ALLOWANCE: usize = 6;
const ROUTE_SEARCH_MAX_STEPS: usize = 80;
// 1900ms は比例配分の基準。実行時間制限 2000ms に対して、最後は固定 2ms で攻める。
const TIME_LIMIT_MS: u128 = 1900;
const FALLBACK_COMPARE_MS: u128 = 1800;
const FALLBACK_ROUTE_BUDGET_MS: u128 = 2;
const HARD_TIME_LIMIT_MS: u128 = 1980;
const TIME_CHECK_INTERVAL: usize = 4;
// 乱数は提出・ローカル比較で再現できるように固定 seed から作る。
// 入力盤面 hash も混ぜるので、ケースごとには異なるが同じケースでは同じ系列になる。
const RNG_SEED: u64 = 0x1234_5678_9abc_def0;

#[derive(Clone, Debug)]
struct XorShift {
    x: u64,
}

impl XorShift {
    fn new(seed: u64) -> Self {
        Self { x: seed.max(1) }
    }

    fn next_u64(&mut self) -> u64 {
        let mut x = self.x;
        x ^= x << 7;
        x ^= x >> 9;
        self.x = x;
        x
    }

    fn next_usize(&mut self, n: usize) -> usize {
        if n == 0 {
            0
        } else {
            (self.next_u64() as usize) % n
        }
    }

    fn next_f64(&mut self) -> f64 {
        const DEN: f64 = (1u64 << 53) as f64;
        ((self.next_u64() >> 11) as f64) / DEN
    }
}

fn splitmix64(mut x: u64) -> u64 {
    x = x.wrapping_add(0x9e37_79b9_7f4a_7c15);
    x = (x ^ (x >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
    x = (x ^ (x >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
    x ^ (x >> 31)
}

fn fixed_seed_from_input(input: &Input) -> u64 {
    let mut h = RNG_SEED ^ ((input.n as u64) << 32);
    for row in &input.a {
        for &v in row {
            h = splitmix64(h ^ v as u64);
        }
    }
    h.max(1)
}

fn elapsed_ms(start_time: Instant) -> u128 {
    start_time.elapsed().as_millis()
}

fn is_time_over(start_time: Instant) -> bool {
    elapsed_ms(start_time) >= HARD_TIME_LIMIT_MS
}

fn route_time_budget_ms(start_time: Instant, need: usize, total: usize) -> u128 {
    let elapsed = elapsed_ms(start_time);
    if elapsed >= HARD_TIME_LIMIT_MS {
        return 0;
    }

    // 1800ms 以降は、1900ms を超えても 0ms にはせず固定 2ms にする。
    // ただし HARD_TIME_LIMIT_MS は越えないように残り時間で cap する。
    if elapsed >= FALLBACK_COMPARE_MS {
        return FALLBACK_ROUTE_BUDGET_MS.min(HARD_TIME_LIMIT_MS - elapsed);
    }

    // 1800ms 未満は「1900ms までの残り時間 / 残り箱数」で均等配分する。
    let remaining_ms = TIME_LIMIT_MS.saturating_sub(elapsed);
    let boxes_left = total.saturating_sub(need).max(1) as u128;
    let per_box_ms = remaining_ms / boxes_left;

    // 整数除算で 0ms になる場合も、1800ms 未満なら固定 2ms を使う。
    if per_box_ms > 0 {
        per_box_ms
    } else {
        FALLBACK_ROUTE_BUDGET_MS.min(HARD_TIME_LIMIT_MS - elapsed)
    }
}

#[derive(Clone, Debug)]
struct Input {
    n: usize,
    a: Vec<Vec<usize>>,
}

fn parse_input() -> Input {
    input! {
        n: usize,
        a: [[usize; n]; n],
    }
    Input { n, a }
}

#[derive(Clone, Copy, Debug)]
struct Operation {
    m: usize,
    d: i32,
}

#[derive(Clone, Debug)]
struct Answer {
    belts: Vec<Vec<(usize, usize)>>,
    ops: Vec<Operation>,
    removed: usize,
}

// 2 行 r, r+1 を囲む 2xN 閉路。
// 上段: 左 -> 右、下段: 右 -> 左。
// 例: (r,0),(r,1),...,(r,N-1),(r+1,N-1),...,(r+1,0)
fn build_horizontal_pair_loop(n: usize, r: usize) -> Vec<(usize, usize)> {
    assert!(r + 1 < n);
    let mut cells = Vec::with_capacity(2 * n);
    for j in 0..n {
        cells.push((r, j));
    }
    for j in (0..n).rev() {
        cells.push((r + 1, j));
    }
    debug_assert!(is_valid_cycle(n, &cells));
    cells
}

// 2 列 c, c+1 を囲む Nx2 閉路。
// 左列: 上 -> 下、右列: 下 -> 上。
// 例: (0,c),(1,c),...,(N-1,c),(N-1,c+1),...,(0,c+1)
fn build_vertical_pair_loop(n: usize, c: usize) -> Vec<(usize, usize)> {
    assert!(c + 1 < n);
    let mut cells = Vec::with_capacity(2 * n);
    for i in 0..n {
        cells.push((i, c));
    }
    for i in (0..n).rev() {
        cells.push((i, c + 1));
    }
    debug_assert!(is_valid_cycle(n, &cells));
    cells
}

fn build_belts(n: usize) -> Vec<Vec<(usize, usize)>> {
    assert!(n % 2 == 0);
    let mut belts = Vec::with_capacity(n);

    // 0..N/2-1: 横ループ
    for r in (0..n).step_by(2) {
        belts.push(build_horizontal_pair_loop(n, r));
    }

    // N/2..N-1: 縦ループ
    for c in (0..n).step_by(2) {
        belts.push(build_vertical_pair_loop(n, c));
    }

    debug_assert!(check_membership_at_most_two(n, &belts));
    belts
}

fn is_valid_cycle(n: usize, cells: &[(usize, usize)]) -> bool {
    if cells.len() < 2 {
        return false;
    }
    let mut used = vec![vec![false; n]; n];
    for &(i, j) in cells {
        if i >= n || j >= n || used[i][j] {
            return false;
        }
        used[i][j] = true;
    }
    for x in 0..cells.len() {
        let (i1, j1) = cells[x];
        let (i2, j2) = cells[(x + 1) % cells.len()];
        if i1.abs_diff(i2) + j1.abs_diff(j2) != 1 {
            return false;
        }
    }
    true
}

fn check_membership_at_most_two(n: usize, belts: &[Vec<(usize, usize)>]) -> bool {
    let mut cnt = vec![vec![0usize; n]; n];
    for belt in belts {
        for &(i, j) in belt {
            cnt[i][j] += 1;
            if cnt[i][j] > 2 {
                return false;
            }
        }
    }
    true
}

fn build_indices(n: usize, belts: &[Vec<(usize, usize)>]) -> Vec<Vec<Vec<Option<usize>>>> {
    let mut indices = vec![vec![vec![None; n]; n]; belts.len()];
    for (m, belt) in belts.iter().enumerate() {
        for (p, &(i, j)) in belt.iter().enumerate() {
            indices[m][i][j] = Some(p);
        }
    }
    indices
}

fn find_shortest_route(
    n: usize,
    belts: &[Vec<(usize, usize)>],
    indices: &[Vec<Vec<Option<usize>>>],
    start: (usize, usize),
    goal: (usize, usize),
) -> Vec<Operation> {
    if start == goal {
        return Vec::new();
    }

    let total = n * n;
    let to_id = |i: usize, j: usize| -> usize { i * n + j };
    let from_id = |id: usize| -> (usize, usize) { (id / n, id % n) };

    let s = to_id(start.0, start.1);
    let g = to_id(goal.0, goal.1);
    let mut dist = vec![INF; total];
    let mut prev: Vec<Option<(usize, Operation)>> = vec![None; total];
    let mut que = VecDeque::new();

    dist[s] = 0;
    que.push_back(s);

    while let Some(v) = que.pop_front() {
        if v == g {
            break;
        }
        let (i, j) = from_id(v);
        for m in 0..belts.len() {
            let Some(p) = indices[m][i][j] else {
                continue;
            };
            let l = belts[m].len();
            for &d in &[1_i32, -1_i32] {
                // 重要: 操作後、belt[p] にいた箱は belt[np] へ移動する。
                let np = if d == 1 { (p + 1) % l } else { (p + l - 1) % l };
                let (ni, nj) = belts[m][np];
                let nv = to_id(ni, nj);
                if dist[nv] == INF {
                    dist[nv] = dist[v] + 1;
                    prev[nv] = Some((v, Operation { m, d }));
                    que.push_back(nv);
                }
            }
        }
    }

    debug_assert!(dist[g] < INF);

    let mut route = Vec::new();
    let mut cur = g;
    while cur != s {
        let (p, op) = prev[cur].expect("route must exist");
        route.push(op);
        cur = p;
    }
    route.reverse();
    route
}


fn cell_id(n: usize, p: (usize, usize)) -> usize {
    p.0 * n + p.1
}

fn compute_dist_to_exit(
    n: usize,
    belts: &[Vec<(usize, usize)>],
    indices: &[Vec<Vec<Option<usize>>>],
    exit: (usize, usize),
) -> Vec<usize> {
    let total = n * n;
    let mut dist = vec![INF; total];
    let mut que = VecDeque::new();
    let s = cell_id(n, exit);
    dist[s] = 0;
    que.push_back(exit);

    while let Some((i, j)) = que.pop_front() {
        let cur_id = cell_id(n, (i, j));
        let nd = dist[cur_id] + 1;
        for m in 0..belts.len() {
            let Some(p) = indices[m][i][j] else {
                continue;
            };
            let l = belts[m].len();
            for &dir in &[1_i32, -1_i32] {
                let np = if dir == 1 { (p + 1) % l } else { (p + l - 1) % l };
                let q = belts[m][np];
                let qid = cell_id(n, q);
                if dist[qid] == INF {
                    dist[qid] = nd;
                    que.push_back(q);
                }
            }
        }
    }
    dist
}

fn moved_pos_by_op(
    belts: &[Vec<(usize, usize)>],
    indices: &[Vec<Vec<Option<usize>>>],
    pos: (usize, usize),
    op: Operation,
) -> Option<(usize, usize)> {
    let p = indices[op.m][pos.0][pos.1]?;
    let l = belts[op.m].len();
    let np = if op.d == 1 { (p + 1) % l } else { (p + l - 1) % l };
    Some(belts[op.m][np])
}

fn future_weight(rank: usize) -> i64 {
    // rank = v - need. 小さい番号ほど強く見る。
    match rank {
        0 => 0,
        1 => 200,
        2 => 150,
        3..=5 => 100,
        6..=10 => 50,
        11..=20 => 20,
        21..=50 => 8,
        _ => 2,
    }
}

fn evaluate_candidate_operation(
    n: usize,
    belts: &[Vec<(usize, usize)>],
    indices: &[Vec<Vec<Option<usize>>>],
    dist_to_exit: &[usize],
    grid: &[Vec<Option<usize>>],
    pos_of_box: &[Option<(usize, usize)>],
    need: usize,
    op: Operation,
    prev_op: Option<Operation>,
    exit: (usize, usize),
) -> Option<i64> {
    let total = n * n;
    let cur_pos = pos_of_box[need]?;
    let next_pos = moved_pos_by_op(belts, indices, cur_pos, op)?;
    let cur_dist = dist_to_exit[cell_id(n, cur_pos)] as i64;
    let next_dist = dist_to_exit[cell_id(n, next_pos)] as i64;
    let need_delta = cur_dist - next_dist;

    // 今搬出すべき箱を必ず搬出口へ近づける手だけ採用する。
    // これにより、1手貪欲でも need は単調に出口へ進む。
    if need_delta <= 0 {
        return None;
    }

    let mut score = 100_000 * need_delta;
    if next_pos == exit {
        score += 10_000_000;
    }

    // この手で出口に来る箱が need なら強く加点。
    // apply 後に grid[exit] へ入る値を直接見る。
    if let Some(v) = grid[cur_pos.0][cur_pos.1] {
        if v == need && next_pos == exit {
            score += 10_000_000;
        }
    }

    // 残りの前半、つまり need から残り半分程度までを見る。
    let remaining = total - need;
    let window = (remaining / 2).max(1);
    let upper = (need + window).min(total - 1);

    for v in need + 1..=upper {
        let Some(p) = pos_of_box[v] else {
            continue;
        };
        let old_dist = dist_to_exit[cell_id(n, p)] as i64;
        let new_p = moved_pos_by_op(belts, indices, p, op).unwrap_or(p);
        let new_dist = dist_to_exit[cell_id(n, new_p)] as i64;
        let delta = old_dist - new_dist;
        let w = future_weight(v - need);

        if delta > 0 {
            score += w * delta;
        } else if delta < 0 {
            score += w * delta; // 遠ざかる小さい箱には減点
        }
    }

    // 同一ベルトの即逆回しは、未来評価で同点になったときに振動しやすいので軽く避ける。
    if let Some(prev) = prev_op {
        if prev.m == op.m && prev.d + op.d == 0 {
            score -= 30;
        }
    }

    Some(score)
}

fn select_weighted_greedy_operation(
    n: usize,
    belts: &[Vec<(usize, usize)>],
    indices: &[Vec<Vec<Option<usize>>>],
    dist_to_exit: &[usize],
    grid: &[Vec<Option<usize>>],
    pos_of_box: &[Option<(usize, usize)>],
    need: usize,
    prev_op: Option<Operation>,
    exit: (usize, usize),
) -> Option<Operation> {
    let cur_pos = pos_of_box[need]?;
    let mut best: Option<(i64, Operation)> = None;

    // need が属する横ループ・縦ループだけを見る。
    // それぞれ d=±1 のうち、need が搬出口距離を縮める向きが候補になる。
    for m in 0..belts.len() {
        if indices[m][cur_pos.0][cur_pos.1].is_none() {
            continue;
        }
        for &d in &[1_i32, -1_i32] {
            let op = Operation { m, d };
            let Some(score) = evaluate_candidate_operation(
                n,
                belts,
                indices,
                dist_to_exit,
                grid,
                pos_of_box,
                need,
                op,
                prev_op,
                exit,
            ) else {
                continue;
            };
            if best.map_or(true, |(bs, _)| score > bs) {
                best = Some((score, op));
            }
        }
    }

    best.map(|(_, op)| op)
}


fn collect_candidate_operations(
    n: usize,
    belts: &[Vec<(usize, usize)>],
    indices: &[Vec<Vec<Option<usize>>>],
    dist_to_exit: &[usize],
    grid: &[Vec<Option<usize>>],
    pos_of_box: &[Option<(usize, usize)>],
    need: usize,
    prev_op: Option<Operation>,
    exit: (usize, usize),
) -> Vec<(i64, Operation)> {
    let Some(cur_pos) = pos_of_box[need] else {
        return Vec::new();
    };
    let mut cand = Vec::new();

    // 基本は need が乗っている横ループ・縦ループだけを見る。
    // 各ループの d=±1 のうち、need が搬出口距離を縮めるものが候補。
    for m in 0..belts.len() {
        if indices[m][cur_pos.0][cur_pos.1].is_none() {
            continue;
        }
        for &d in &[1_i32, -1_i32] {
            let op = Operation { m, d };
            if let Some(score) = evaluate_candidate_operation(
                n,
                belts,
                indices,
                dist_to_exit,
                grid,
                pos_of_box,
                need,
                op,
                prev_op,
                exit,
            ) {
                cand.push((score, op));
            }
        }
    }

    cand.sort_by(|a, b| b.0.cmp(&a.0));
    cand
}

fn manhattan_to_exit(p: (usize, usize), exit: (usize, usize)) -> i64 {
    p.0.abs_diff(exit.0) as i64 + p.1.abs_diff(exit.1) as i64
}

fn route_future_weight(rank: usize) -> i64 {
    match rank {
        1 => 200,
        2 => 150,
        3 => 110,
        4 => 80,
        5 => 60,
        6 => 45,
        7 => 35,
        8 => 25,
        9 => 18,
        10 => 12,
        _ => 0,
    }
}

fn evaluate_after_route(
    n: usize,
    pos_of_box: &[Option<(usize, usize)>],
    need: usize,
    route_len: usize,
    exit: (usize, usize),
) -> i64 {
    // 小さいほど良い。今の1個を遅らせすぎないよう、手数にも明確なコストを入れる。
    let total = n * n;
    let mut cost = route_len as i64 * 700;
    for rank in 1..=10 {
        let v = need + rank;
        if v >= total {
            break;
        }
        if let Some(p) = pos_of_box[v] {
            cost += route_future_weight(rank) * manhattan_to_exit(p, exit);
        }
    }
    cost
}

fn choose_operation_from_candidates(
    cand: &[(i64, Operation)],
    rng: &mut XorShift,
    randomized: bool,
) -> Option<Operation> {
    if cand.is_empty() {
        return None;
    }
    if !randomized || cand.len() == 1 {
        return Some(cand[0].1);
    }

    // 上位候補から少しランダムに選ぶ。上位ほど選ばれやすいようにする。
    let k = cand.len().min(4);
    let mut best_idx = rng.next_usize(k);
    // 2回引いて順位が良い方を採用する簡易トーナメント。
    let other = rng.next_usize(k);
    if other < best_idx {
        best_idx = other;
    }
    Some(cand[best_idx].1)
}

fn build_route_until_need_removed(
    n: usize,
    belts: &[Vec<(usize, usize)>],
    indices: &[Vec<Vec<Option<usize>>>],
    dist_to_exit: &[usize],
    grid0: &[Vec<Option<usize>>],
    pos0: &[Option<(usize, usize)>],
    need: usize,
    prev_op0: Option<Operation>,
    exit: (usize, usize),
    rng: &mut XorShift,
    randomized: bool,
    max_steps: usize,
) -> Option<(Vec<Operation>, Vec<Vec<Option<usize>>>, Vec<Option<(usize, usize)>>, Option<Operation>)> {
    let mut grid = grid0.to_vec();
    let mut pos_of_box = pos0.to_vec();
    let mut prev_op = prev_op0;
    let mut route = Vec::new();

    if grid[exit.0][exit.1] == Some(need) {
        grid[exit.0][exit.1] = None;
        pos_of_box[need] = None;
        return Some((route, grid, pos_of_box, prev_op));
    }

    for _ in 0..max_steps {
        let cand = collect_candidate_operations(
            n,
            belts,
            indices,
            dist_to_exit,
            &grid,
            &pos_of_box,
            need,
            prev_op,
            exit,
        );

        let op = match choose_operation_from_candidates(&cand, rng, randomized) {
            Some(op) => op,
            None => {
                // 念のため、候補が消えたら最短路の先頭にフォールバック。
                let start = pos_of_box[need]?;
                let shortest = find_shortest_route(n, belts, indices, start, exit);
                if shortest.is_empty() {
                    return None;
                }
                shortest[0]
            }
        };

        apply_operation(&belts[op.m], &mut grid, &mut pos_of_box, op.d);
        route.push(op);
        prev_op = Some(op);

        if grid[exit.0][exit.1] == Some(need) {
            grid[exit.0][exit.1] = None;
            pos_of_box[need] = None;
            return Some((route, grid, pos_of_box, prev_op));
        }
    }

    None
}

fn select_route_by_local_sa(
    n: usize,
    belts: &[Vec<(usize, usize)>],
    indices: &[Vec<Vec<Option<usize>>>],
    dist_to_exit: &[usize],
    grid: &[Vec<Option<usize>>],
    pos_of_box: &[Option<(usize, usize)>],
    need: usize,
    prev_op: Option<Operation>,
    exit: (usize, usize),
    rng: &mut XorShift,
    start_time: Instant,
    route_budget_ms: u128,
) -> Option<(Vec<Operation>, Vec<Vec<Option<usize>>>, Vec<Option<(usize, usize)>>, Option<Operation>)> {
    let base = build_route_until_need_removed(
        n,
        belts,
        indices,
        dist_to_exit,
        grid,
        pos_of_box,
        need,
        prev_op,
        exit,
        rng,
        false,
        ROUTE_SEARCH_MAX_STEPS,
    )?;
    let base_len = base.0.len();
    let max_steps = (base_len + ROUTE_EXTRA_ALLOWANCE).min(ROUTE_SEARCH_MAX_STEPS);

    let mut cur = base.clone();
    let mut cur_cost = evaluate_after_route(n, &cur.2, need, cur.0.len(), exit);
    let mut best = cur.clone();
    let mut best_cost = cur_cost;

    let start_elapsed = elapsed_ms(start_time);
    let deadline_ms = (start_elapsed + route_budget_ms).min(HARD_TIME_LIMIT_MS);
    let mut trial = 0usize;

    // 試行回数上限では止めず、この need に割り当てられた時間を使い切るまで回す。
    // ただし全体の安全上限 HARD_TIME_LIMIT_MS は常に守る。
    while route_budget_ms > 0 {
        if trial % TIME_CHECK_INTERVAL == 0 {
            let now = elapsed_ms(start_time);
            if now >= HARD_TIME_LIMIT_MS || now >= deadline_ms {
                break;
            }
        }

        let cand = match build_route_until_need_removed(
            n,
            belts,
            indices,
            dist_to_exit,
            grid,
            pos_of_box,
            need,
            prev_op,
            exit,
            rng,
            true,
            max_steps,
        ) {
            Some(v) => v,
            None => {
                trial += 1;
                continue;
            }
        };

        // 遠回りしすぎる搬出は評価以前に捨てる。
        if cand.0.len() > base_len + ROUTE_EXTRA_ALLOWANCE {
            trial += 1;
            continue;
        }

        let cand_cost = evaluate_after_route(n, &cand.2, need, cand.0.len(), exit);
        let now = elapsed_ms(start_time);
        let elapsed_in_route = now.saturating_sub(start_elapsed);
        let progress = (elapsed_in_route as f64 / route_budget_ms.max(1) as f64).clamp(0.0, 1.0);
        let temp = 2500.0 * (1.0 - progress) + 50.0;
        let diff = cur_cost as i64 - cand_cost as i64;
        let accept = diff > 0 || rng.next_f64() < ((diff as f64) / temp).exp();
        if accept {
            cur = cand.clone();
            cur_cost = cand_cost;
        }
        if cand_cost < best_cost {
            best = cand;
            best_cost = cand_cost;
        }
        trial += 1;
    }

    Some(best)
}

fn apply_operation(
    belt: &[(usize, usize)],
    grid: &mut [Vec<Option<usize>>],
    pos_of_box: &mut [Option<(usize, usize)>],
    d: i32,
) {
    let l = belt.len();
    let mut next_values = vec![None; l];

    for x in 0..l {
        let to = if d == 1 { (x + 1) % l } else { (x + l - 1) % l };
        let (i, j) = belt[x];
        next_values[to] = grid[i][j];
    }

    for x in 0..l {
        let (i, j) = belt[x];
        grid[i][j] = next_values[x];
        if let Some(v) = next_values[x] {
            pos_of_box[v] = Some((i, j));
        }
    }
}

fn calc_score(n: usize, removed: usize, t: usize) -> i64 {
    let total = n * n;
    if removed == total {
        let tt = t.max(1) as f64;
        1_000_000 + (1_000_000.0 * (100_000.0 / tt).log2()).round() as i64
    } else {
        (1_000_000.0 * removed as f64 / total as f64).round() as i64
    }
}

fn solve_horizontal_vertical(input: &Input) -> Answer {
    let start_time = Instant::now();
    let n = input.n;
    assert_eq!(n, N_FIXED);

    let belts = build_belts(n);
    let indices = build_indices(n, &belts);
    let exit = (0usize, n / 2);
    let total = n * n;

    let mut grid = vec![vec![None; n]; n];
    let mut pos_of_box = vec![None; total];
    for i in 0..n {
        for j in 0..n {
            let v = input.a[i][j];
            grid[i][j] = Some(v);
            pos_of_box[v] = Some((i, j));
        }
    }

    let mut ops = Vec::new();
    let mut need = 0usize;

    // 初期状態で 0 が搬出口にある場合のみ、操作前に搬出される。
    if grid[exit.0][exit.1] == Some(0) {
        grid[exit.0][exit.1] = None;
        pos_of_box[0] = None;
        need += 1;
    }

    let dist_to_exit = compute_dist_to_exit(n, &belts, &indices, exit);
    let mut prev_op: Option<Operation> = None;
    let mut rng = XorShift::new(fixed_seed_from_input(input));

    while need < total && ops.len() < MAX_T {
        if is_time_over(start_time) {
            break;
        }

        if pos_of_box[need].is_none() {
            need += 1;
            continue;
        }

        // すでに搬出口にいる場合は、操作せずに搬出する。
        if grid[exit.0][exit.1] == Some(need) {
            grid[exit.0][exit.1] = None;
            pos_of_box[need] = None;
            need += 1;
            continue;
        }

        let route_budget_ms = route_time_budget_ms(start_time, need, total);

        let Some((route, next_grid, next_pos_of_box, next_prev_op)) = select_route_by_local_sa(
            n,
            &belts,
            &indices,
            &dist_to_exit,
            &grid,
            &pos_of_box,
            need,
            prev_op,
            exit,
            &mut rng,
            start_time,
            route_budget_ms,
        ) else {
            break;
        };

        if ops.len() + route.len() > MAX_T {
            break;
        }

        ops.extend(route);
        grid = next_grid;
        pos_of_box = next_pos_of_box;
        prev_op = next_prev_op;
        need += 1;
    }

    Answer { belts, ops, removed: need }
}

fn print_answer(ans: &Answer) {
    println!("{}", ans.belts.len());
    for belt in &ans.belts {
        print!("{}", belt.len());
        for &(i, j) in belt {
            print!(" {} {}", i, j);
        }
        println!();
    }

    println!("{}", ans.ops.len());
    for op in &ans.ops {
        println!("{} {}", op.m, op.d);
    }
}

fn main() {
    let input = parse_input();
    let ans = solve_horizontal_vertical(&input);
    print_answer(&ans);

    let score = calc_score(input.n, ans.removed, ans.ops.len());
    // simulator.py は stderr の最後から2行目を json.loads しているため、
    // eprintln! はこの 1 行だけにしておく。
    eprintln!(
        "{{ \"score\": {}, \"turn\": {}  }}",
        score,
        ans.ops.len(),
    );
}

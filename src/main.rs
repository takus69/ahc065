use proconio::input;
use std::collections::VecDeque;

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

    while need < total && ops.len() < MAX_T {
        let start = match pos_of_box[need] {
            Some(p) => p,
            None => {
                need += 1;
                continue;
            }
        };

        // 横/縦ペアループ上の実移動で、搬出口までの最短手順を取る。
        // これはおおむね「縦で搬出口の行へ寄せる -> 横で搬出口列へ寄せる」またはその逆になる。
        let route = find_shortest_route(n, &belts, &indices, start, exit);
        if ops.len() + route.len() > MAX_T {
            break;
        }

        for op in route {
            apply_operation(&belts[op.m], &mut grid, &mut pos_of_box, op.d);
            ops.push(op);

            if grid[exit.0][exit.1] == Some(need) {
                grid[exit.0][exit.1] = None;
                pos_of_box[need] = None;
                need += 1;
                break;
            }
        }

        // start == exit の場合など、route が空でも搬出できるようにする。
        if need < total && grid[exit.0][exit.1] == Some(need) {
            grid[exit.0][exit.1] = None;
            pos_of_box[need] = None;
            need += 1;
        }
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
    let e = input.n * input.n - ans.removed;

    // simulator.py は stderr の最後から2行目を json.loads しているため、
    // eprintln! はこの 1 行だけにしておく。
    eprintln!(
        "{{ \"score\": {}, \"turn\": {} }}",
        score,
        ans.ops.len(),
    );
}

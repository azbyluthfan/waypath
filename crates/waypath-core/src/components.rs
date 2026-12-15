//! Largest strongly connected component per mode, so query points snap onto
//! the main network instead of an isolated road (a park road, a gated estate,
//! a fragment cut off by one-way tagging).

use crate::graph::{Graph, NodeId};
use crate::types::Mode;

/// For each edge, a bit per mode set when both ends are in that mode's
/// largest strongly connected component (turn restrictions are ignored here).
pub fn main_component_mask(g: &Graph) -> Vec<u8> {
    let per_mode: Vec<Vec<bool>> = std::thread::scope(|s| {
        let hs: Vec<_> = Mode::ALL
            .iter()
            .map(|&m| s.spawn(move || largest_scc(g, m)))
            .collect();
        hs.into_iter()
            .map(|h| h.join().expect("scc thread"))
            .collect()
    });
    g.edges()
        .iter()
        .map(|r| {
            Mode::ALL.iter().fold(0u8, |acc, &m| {
                let in_main = &per_mode[m as usize];
                if r.allows(m) && in_main[r.tail as usize] && in_main[r.head as usize] {
                    acc | m.bit()
                } else {
                    acc
                }
            })
        })
        .collect()
}

/// Kosaraju with explicit stacks. Returns membership of the largest SCC.
fn largest_scc(g: &Graph, mode: Mode) -> Vec<bool> {
    let n = g.num_nodes();
    let mut visited = vec![false; n];
    let mut order: Vec<NodeId> = Vec::with_capacity(n);
    // (node, next out-edge to look at)
    let mut stack: Vec<(NodeId, u32)> = Vec::new();
    for start in 0..n as NodeId {
        if visited[start as usize] {
            continue;
        }
        visited[start as usize] = true;
        stack.push((start, g.out_edges(start).start));
        while let Some(top) = stack.last_mut() {
            let (v, next) = *top;
            let end = g.out_edges(v).end;
            let mut e = next;
            while e < end && !(g.edge(e).allows(mode) && !visited[g.edge(e).head as usize]) {
                e += 1;
            }
            if e < end {
                top.1 = e + 1;
                let w = g.edge(e).head;
                visited[w as usize] = true;
                stack.push((w, g.out_edges(w).start));
            } else {
                order.push(v);
                stack.pop();
            }
        }
    }

    const UNSET: u32 = u32::MAX;
    let mut comp = vec![UNSET; n];
    let mut sizes: Vec<u32> = Vec::new();
    let mut work: Vec<NodeId> = Vec::new();
    for &root in order.iter().rev() {
        if comp[root as usize] != UNSET {
            continue;
        }
        let id = sizes.len() as u32;
        sizes.push(0);
        comp[root as usize] = id;
        work.push(root);
        while let Some(v) = work.pop() {
            sizes[id as usize] += 1;
            for &e in g.in_edges(v) {
                let r = g.edge(e);
                if r.allows(mode) && comp[r.tail as usize] == UNSET {
                    comp[r.tail as usize] = id;
                    work.push(r.tail);
                }
            }
        }
    }
    let Some(best) = (0..sizes.len()).max_by_key(|&i| sizes[i]) else {
        return vec![false; n];
    };
    comp.iter().map(|&c| c == best as u32).collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::search::testgraph::grid;
    use crate::types::ACCESS_ALL;

    #[test]
    fn isolated_one_way_trap_is_not_main() {
        // Grid 4x4; the road between (0,0)-(0,1) is one-way into (0,0), and
        // (0,0)-(1,0) is one-way into (0,0): node (0,0) can't be left by car.
        let g = grid(4, |r, c, r2, c2, s| {
            if (r, c, r2, c2) == (0, 0, 0, 1) || (r, c, r2, c2) == (0, 0, 1, 0) {
                s.access_fwd = ACCESS_ALL & !Mode::Car.bit();
            }
        });
        let mask = main_component_mask(&g);
        let into_corner: Vec<_> = (0..g.num_edges() as u32)
            .filter(|&e| g.edge(e).head == 0)
            .collect();
        assert!(!into_corner.is_empty());
        for e in into_corner {
            assert_eq!(
                mask[e as usize] & Mode::Car.bit(),
                0,
                "car trap edge must not be main"
            );
            assert_ne!(mask[e as usize] & Mode::Walk.bit(), 0, "walking is fine");
        }
        let main_car = mask.iter().filter(|m| *m & Mode::Car.bit() != 0).count();
        assert!(main_car > g.num_edges() / 2);
    }
}

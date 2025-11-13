use std::collections::VecDeque;

/// Implements the Ford-Fulkerson algorithm (using BFS, i.e., Edmonds-Karp)
/// to find the maximum flow from a source to a sink node.
///
/// # Arguments
/// * `graph` - A 2D vector representing the capacity graph. `graph[u][v]` is
///             the capacity of the edge from node `u` to node `v`.
/// * `source` - The source node (index).
/// * `sink` - The sink (or target) node (index).
///
/// # Returns
/// An `i32` value representing the maximum flow from source to sink.
pub fn ford_fulkerson(graph: &Vec<Vec<i32>>, source: usize, sink: usize) -> i32 {
    let v_count = graph.len();
    if v_count == 0 {
        return 0;
    }

    // Create a residual graph, initialized with the original capacities.
    // This graph will be modified as we find augmenting paths.
    let mut r_graph = graph.clone();

    // This array is filled by `bfs` to store the augmenting path.
    // parent[i] = Some(j) means we reached node `i` from node `j`.
    let mut parent = vec![None; v_count];

    let mut max_flow = 0;

    // Loop as long as there is an augmenting path from source to sink
    // in the residual graph.
    while bfs(&r_graph, source, sink, &mut parent) {
        // --- 1. A path was found, so find the bottleneck capacity ---
        let mut path_flow = i32::MAX;
        let mut v = sink;

        // Traverse the path from sink to source to find the
        // minimum residual capacity (the bottleneck).
        while let Some(u) = parent[v] {
            path_flow = path_flow.min(r_graph[u][v]);
            v = u;
            if v == source {
                break; // Reached the source
            }
        }

        // --- 2. Update the residual graph ---
        let mut v = sink;
        // Traverse the path again, this time updating the residual capacities.
        while let Some(u) = parent[v] {
            // Decrease capacity of the forward edge
            r_graph[u][v] -= path_flow;
            
            // Increase capacity of the backward edge (for "undoing" flow)
            r_graph[v][u] += path_flow;
            
            v = u;
            if v == source {
                break; // Reached the source
            }
        }

        // --- 3. Add this path's flow to the total max flow ---
        max_flow += path_flow;
    }

    max_flow
}

/// A Breadth-First Search (BFS) to find an augmenting path
/// in the residual graph `r_graph`.
///
/// # Arguments
/// * `r_graph` - The current residual capacity graph.
/// * `s` - The source node.
/// * `t` - The sink (target) node.
/// * `parent` - A mutable vector to be filled with the path.
///
/// # Returns
/// `true` if a path from `s` to `t` was found, `false` otherwise.
fn bfs(r_graph: &Vec<Vec<i32>>, s: usize, t: usize, parent: &mut Vec<Option<usize>>) -> bool {
    let v_count = r_graph.len();
    
    // Tracks visited nodes for this BFS run
    let mut visited = vec![false; v_count];
    
    // Standard BFS queue
    let mut queue = VecDeque::new();

    // Start BFS from the source
    queue.push_back(s);
    visited[s] = true;
    parent[s] = None; // Source has no parent

    while let Some(u) = queue.pop_front() {
        // If we've reached the sink, we are done
        if u == t {
            return true;
        }

        // Check all adjacent nodes
        for v in 0..v_count {
            // If node `v` hasn't been visited and there is residual
            // capacity to move from `u` to `v` (r_graph[u][v] > 0)...
            if !visited[v] && r_graph[u][v] > 0 {
                queue.push_back(v);
                visited[v] = true;
                parent[v] = Some(u); // Record the path: we got to `v` from `u`
            }
        }
    }

    // If the loop finishes without reaching the sink
    false
}

// --- Example Usage ---
fn main() {
    // Example graph from CLRS (Introduction to Algorithms)
    // 6 vertices (0=s, 5=t)
    let v_count = 6;
    let mut graph = vec![vec![0; v_count]; v_count];

    // Source (0)
    graph[0][1] = 16;
    graph[0][2] = 13;

    // Node 1
    graph[1][2] = 10;
    graph[1][3] = 12;

    // Node 2
    graph[2][1] = 4;
    graph[2][4] = 14;

    // Node 3
    graph[3][2] = 9;
    graph[3][5] = 20; // to Sink (5)

    // Node 4
    graph[4][3] = 7;
    graph[4][5] = 4; // to Sink (5)

    let source = 0;
    let sink = 5;

    let max_flow = ford_fulkerson(&graph, source, sink);

    println!("The maximum flow from {} to {} is: {}", source, sink, max_flow);
    // Expected output: 23
}
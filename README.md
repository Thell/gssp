# Greedy Shortest Shared Paths (GSSP)

**Greedy Shortest Shared Paths (GSSP)** is a Steiner‑forest approximation routine for node‑weighted graphs.  
It incrementally builds a shared routing structure by repeatedly selecting and “buying” biased shortest paths, using a combination of graph reduction, bucket‑based shortest‑path search, dynamic augmentation, and connectivity tracking.

This repository contains **trial implementations** of GSSP for experimentation, benchmarking, and comparison against classical Steiner heuristics and primal‑dual methods.

---

## Overview

GSSP constructs a Steiner forest by iteratively:

- computing shortest paths between terminal pairs,
- selecting the best candidate path under the current graph state,
- “buying” that path and reinforcing it via zero‑weight augmentation,
- and repeating until all pairs are connected.

Unlike naive greedy shortest‑path approaches, GSSP **biases future paths toward previously purchased structure**, producing a shared backbone rather than a collection of disjoint corridors.

---

## Key Ideas

### Graph Reduction
Large portions of a node‑weighted planar graph (especially pendant chains) can be safely collapsed.  
GSSP removes leaf chains and maps terminals to their surviving ancestors, reducing search space and eliminating unnecessary frontier churn.

### Edge‑Weighted Transformation
Node weights are transferred to incoming edges, producing a graph with **small integer edge weights (0–3)**.  
This enables the use of bucket‑based shortest‑path algorithms.

### Bi‑Directional Dial’s Algorithm with Cutoffs
Shortest paths are computed using a **bi‑directional variant of Dial’s algorithm**, which is extremely efficient when edge weights are small integers.

Performance is further improved by:

- **cutoff distances** derived from a contraction hierarchy (CH) built once at initialization,
- **bucket indexing without modulo arithmetic** (only 4 buckets),
- and **early termination** when the frontier exceeds the cutoff.

This combination yields near‑constant‑time shortest‑path queries in practice.

### Zero‑Weight Augmentation
When a path is purchased, all **incoming edges** to its nodes are set to zero weight.  
This biases future shortest‑path searches toward the existing structure, encouraging shared corridors and reducing fragmentation.

### Connectivity Skipping via DSTree
A dynamic connectivity structure (DSTree) is maintained as edges are added.  
Before running a shortest‑path search, GSSP checks whether a terminal pair is already connected.  
If so, the pair is skipped entirely, reducing the number of shortest‑path calls.

### Primal‑Dual Batching
Terminal pairs are grouped into batches using the ordering induced by a primal‑dual frontier expansion.  
This reduces the effective quadratic growth of the greedy loop by focusing each iteration on a smaller, time‑ordered subset of pairs.

---

## Algorithm Flow

```
1. Reduce graph (pendant removal)
2. Build contraction hierarchy (CH)
3. Transform terminal pairs to reduced-graph pairs
4. Generate CH-based cutoffs
5. Batch pairs using primal-dual frontier ordering
6. Zero-weight augment initial terminals
7. For each batch:
8.   repeat:
9.     Obtain lowest remaining cutoff
10.    For each pair in batch:
11.      If already done, skip
12.      If connected in DSTree, mark done and skip
13.      Compute path via bi-directional Dial’s with cutoff
14.      Track best candidate
15.    If no candidate found, retry without cutoff or exit
16.    Zero-weight augment best path
17.    Insert edges into DSTree
18.    Mark pair as done
```


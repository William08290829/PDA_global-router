# PDA HW4 — Global Router

Homework 4 for CS6135 VLSI Physical Design Automation: a global router on a grid graph.

## Problem

The chip area is divided into a `W × H` grid of global cells. Each pair of adjacent cells is connected by an edge with a capacity:

- Every horizontal edge has capacity `capH`, and every vertical edge has capacity `capV`.
- The number of nets passing through an edge is its demand.
- The amount by which demand exceeds capacity is the edge's **overflow**.

Given a set of 2-pin nets, the router finds a path connecting the two pins of each net. Coordinates are grid-based, with `(0, 0)` at the lower-left G-cell, and every edge has length 1. The objectives are:

1. **Minimize the total overflow** over all edges (primary objective)
2. **Minimize the total wirelength** of all nets (secondary objective)

## Input / Output Format

**Input** (`testcase/*.txt`)

```text
Grid <W> <H>
Capacity <capH> <capV>
NumNets <N>
Net <netName> 2
Pin <pinName> <x> <y>
Pin <pinName> <x> <y>
...
```

**Output** (`output/*.out`): each net's route must be a simple path. It is written as horizontal or vertical segments between its critical points (the start point, the end point, and every turning point).

```text
Wirelength <total>
Net <netName>
Segment <x1> <y1> <x2> <y2>
...
```

## Build and Run

Requires `g++` (C++11) and `make` on Linux or WSL.

```bash
# Build; the executable is placed at bin/hw4
cd src
make            # Release build (-O3)
make DEBUG=1    # Debug build (-O0 -g, with AddressSanitizer / UBSan)
make clean      # Remove build artifacts
cd ..

# Run: ./bin/hw4 <input> <output>
./bin/hw4 testcase/public1.txt output/public1.out

# Run all public cases
for i in 1 2 3 4; do ./bin/hw4 testcase/public$i.txt output/public$i.out; done
```

## Verification

Use the TA-provided verifier to check that an output is legal and to report its overflow and wirelength:

```bash
chmod +x verifier/verify   # if you get "Permission denied"
./verifier/verify testcase/public1.txt output/public1.out
```

A legal output prints `[Success] Your output file satisfies our basic requirements.`

## Results

| Case    | Grid      | Nets   | Overflow | Wirelength | Runtime |
|---------|-----------|--------|----------|------------|---------|
| public1 | 33 × 27   | 2244   | 0        | 7117       | 0.02 s  |
| public2 | 103 × 104 | 74810  | 0        | 305394     | 1.27 s  |
| public3 | 277 × 277 | 160356 | 0        | 1044452    | 9.13 s  |
| public4 | 236 × 237 | 267929 | 0        | 2311268    | 28.26 s |

Runtimes were measured on WSL (Ubuntu) and will vary by machine.

## Project Structure

```text
├── bin/hw4              # Executable
├── src/
│   ├── main.cpp
│   ├── Makefile
│   ├── Parser/          # Input file and command-line argument parsing
│   ├── Router/          # A* search and rip-up & reroute
│   ├── OutputWriter/    # Segment-format output
│   ├── Structure/       # Grid / Edge / Net / Graph data structures
│   └── Timer/           # Timing utilities
├── testcase/            # Public test cases
├── output/              # Routing results
└── verifier/            # TA-provided checker
```

# Search Algorithms Implementation

This repository contains implementations of various search algorithms for pathfinding problems in the Haifa environment. The algorithms are designed to find optimal or near-optimal paths from an initial state to goal states.

## Overview

The `Algorithms.py` file contains four different search algorithm implementations:

1. **Breadth-First Search (BFS)** - `BFSGAgent`
2. **Greedy Best-First Search** - `GreedyAgent`
3. **Weighted A\* Search** - `WeightedAStarAgent`
4. **A\* Search** - `AStarAgent`

## Dependencies

- `numpy` - For numerical computations
- `heapdict` - For priority queue implementation
- `HaifaEnv` - Custom environment class (imported from local module)
- `typing` - For type hints

## Algorithm Details

### 1. BFSGAgent (Breadth-First Search)

**Purpose**: Finds the shortest path using breadth-first exploration.

**Features**:
- Uses a FIFO queue (list) for frontier management
- Guarantees optimal solution (shortest path)
- Complete and optimal for unweighted graphs
- Uses a visited set to avoid revisiting states

**Time Complexity**: O(b^d) where b is branching factor and d is depth
**Space Complexity**: O(b^d)

### 2. GreedyAgent (Greedy Best-First Search)

**Purpose**: Uses heuristic information to guide search toward the goal.

**Features**:
- Uses Manhattan distance as heuristic function
- Prioritizes nodes with lower heuristic values
- Uses `heapdict` for efficient priority queue operations
- Heuristic is capped at 100 to prevent overflow

**Heuristic Function**: 
```python
h = min(|r1 - r2| + |c1 - c2|, 100)
```
where (r1, c1) is current position and (r2, c2) is goal position.

### 3. WeightedAStarAgent (Weighted A\* Search)

**Purpose**: Combines cost-so-far (g) and heuristic (h) with a weight parameter.

**Features**:
- Configurable weight parameter for heuristic vs. cost trade-off
- Formula: `f = weight * h + (1 - weight) * g`
- Supports re-opening of nodes when better paths are found (for weight < 1)
- Handles infinite costs appropriately

**Weight Behavior**:
- Weight = 1: Pure greedy search (h only)
- Weight = 0: Uniform cost search (g only)
- Weight = 0.5: Standard A* search

### 4. AStarAgent (A\* Search)

**Purpose**: Standard A* implementation using equal weighting of cost and heuristic.

**Features**:
- Uses WeightedAStarAgent with weight = 0.5
- Balanced approach between optimality and efficiency
- Guarantees optimal solution when heuristic is admissible

## Usage

### Basic Usage

```python
from Algorithms import BFSGAgent, GreedyAgent, WeightedAStarAgent, AStarAgent
from HaifaEnv import HaifaEnv

# Initialize environment
env = HaifaEnv()

# Create agent
agent = BFSGAgent()  # or any other agent

# Search for solution
actions, total_cost, nodes_expanded = agent.search(env)

if actions is not None:
    print(f"Solution found!")
    print(f"Actions: {actions}")
    print(f"Total cost: {total_cost}")
    print(f"Nodes expanded: {nodes_expanded}")
else:
    print("No solution found")
```

### Weighted A* with Custom Weight

```python
# For WeightedAStarAgent, specify the weight parameter
agent = WeightedAStarAgent()
actions, total_cost, nodes_expanded = agent.search(env, h_weight=0.3)
```

## Return Values

All search methods return a tuple `(actions, total_cost, nodes_expanded)`:

- **actions**: List of actions to reach the goal (or None if no solution)
- **total_cost**: Total cost of the solution path
- **nodes_expanded**: Number of nodes expanded during search

## Environment Requirements

The algorithms expect a `HaifaEnv` environment with the following methods:

- `reset()`: Reset environment to initial state
- `get_initial_state()`: Get starting state
- `get_goal_states()`: Get list of goal states
- `is_final_state(state)`: Check if state is a goal
- `succ(state)`: Get successors of a state (returns dict of action -> (next_state, cost))
- `to_row_col(state)`: Convert state to (row, column) coordinates

## Algorithm Comparison

| Algorithm | Optimality | Completeness | Time Complexity | Space Complexity |
|-----------|------------|--------------|-----------------|------------------|
| BFS | ✓ Optimal | ✓ Complete | O(b^d) | O(b^d) |
| Greedy | ✗ Not optimal | ✗ Not complete | O(b^m) | O(b^m) |
| A* | ✓ Optimal* | ✓ Complete | O(b^d) | O(b^d) |
| Weighted A* | ✗ Not optimal | ✓ Complete | Varies | Varies |

*Optimal when heuristic is admissible

## Notes

- All algorithms handle infinite costs and null states appropriately
- The heuristic function uses Manhattan distance and is capped at 100
- Weighted A* supports re-opening nodes for better path discovery when weight < 1
- The implementation uses efficient data structures (heapdict) for priority queues

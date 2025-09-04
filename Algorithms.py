import numpy as np

from HaifaEnv import HaifaEnv
from typing import List, Tuple
import heapdict


class BFSGAgent():
    
    def __init__(self) -> None:
        self.env = None

    class Node():
        def __init__(self, state = 0, cost = 0, parent = None, action = None):
            self.state = state
            self.cost = cost
            self.parent = parent
            self.action = action

    def search(self, env: HaifaEnv) -> Tuple[List[int], float, int]:
        self.env = env
        self.env.reset()
        Actions, total_cost, expanded = [], 0, 0

        state = env.get_initial_state()
        node = self.Node(state)
        Frontier = [node]
        Visited = {state: node}

        while Frontier != []:
            active_node = Frontier.pop(0)
            expanded += 1
            for action, successor in self.env.succ(active_node.state).items():
                state, cost = successor[0], successor[1]
                if state == None or state in Visited.keys(): continue
                new_node = self.Node(state, cost, active_node, action)
                Visited[state] = new_node

                if self.env.is_final_state(state):
                    trace = new_node
                    while not trace.parent == None:
                        Actions.append(trace.action)
                        total_cost = total_cost + trace.cost
                        trace = trace.parent
                    Actions.reverse()
                    return Actions, total_cost, expanded

                Frontier.append(new_node)

        return None, None, None
        

class GreedyAgent():

    def __init__(self) -> None:
        self.env = None

    class Node():
        def __init__(self, env, state, cost = 0, parent = None, action = None):
            self.state = state
            self.cost = cost
            self.parent = parent
            self.action = action

            value = np.inf
            r1, c1 = env.to_row_col(state)
            for goal in env.get_goal_states():
                r2, c2 = env.to_row_col(goal)
                value = min(value, abs(r1 - r2) + abs(c1 - c2))
            self.h = min(value, 100)

    def search(self, env: HaifaEnv) -> Tuple[List[int], float, int]:
        self.env = env
        self.env.reset()
        Actions, total_cost, expanded = [], 0, 0

        state = env.get_initial_state()
        node = self.Node(self.env, state)

        Frontier = heapdict.heapdict()
        Frontier[state] = (node.h, state, node)
        Closed = {}

        while Frontier != []:
            _, active_state, active_node = Frontier.popitem()[1] # popitem() -> (state, (node.f, state, node))
            Closed[active_state] = active_node

            if self.env.is_final_state(active_state):
                trace = active_node
                while not trace.parent == None:
                    Actions.append(trace.action)
                    total_cost = total_cost + trace.cost
                    trace = trace.parent
                Actions.reverse()
                return Actions, total_cost, expanded

            expanded += 1
            for action, successor in self.env.succ(active_state).items():
                state, cost = successor[0], successor[1]
                if state == None: break # (Hole)
                if not state in Closed.keys() and not state in Frontier.keys(): # (NOT IN OPEN OR CLOSED)
                    new_node = self.Node(self.env, state, cost, active_node, action)
                    Frontier[state] = (new_node.h, state, new_node)

        return None, None, None


class WeightedAStarAgent():

    def __init__(self) -> None:
        self.env = None

    class Node():
        def __init__(self, env, weight, state, cost = 0, parent = None, action = None):
            self.state = state
            self.cost = cost
            self.parent = parent
            self.action = action

            # calculate "Haifa" heuristic:
            h = np.inf
            r1, c1 = env.to_row_col(state)
            for goal in env.get_goal_states():
                r2, c2 = env.to_row_col(goal)
                h = min(h, abs(r1 - r2) + abs(c1 - c2))
            self.h = min(h, 100)

            # calculate f,g values:
            self.f = weight * self.h
            if parent == None:
                self.g = 0
            elif cost == np.inf:
                self.g = np.inf
                if weight < 1:
                    self.f = np.inf
            else:
                self.g = parent.g + cost
                self.f += (1 - weight) * self.g

    def search(self, env: HaifaEnv, h_weight) -> Tuple[List[int], float, int]:
        self.env = env
        self.env.reset()
        Actions, total_cost, expanded = [], 0, 0

        state = env.get_initial_state()
        node = self.Node(self.env, h_weight, state)
        Frontier = heapdict.heapdict()
        Frontier[state] = (node.f, state, node)
        Closed = {}

        while Frontier != []:
            _, active_state, active_node = Frontier.popitem()[1] # popitem() -> (state, (node.f, state, node))
            Closed[active_state] = active_node

            if self.env.is_final_state(active_state):
                total_cost = active_node.g
                trace = active_node
                while not trace.parent == None:
                    Actions.append(trace.action)
                    trace = trace.parent
                Actions.reverse()
                return Actions, total_cost, expanded

            expanded += 1
            for action, successor in self.env.succ(active_state).items():
                state, cost = successor[0], successor[1]
                if state == None: break # (Hole)
                new_node = self.Node(self.env, h_weight, state, cost, active_node, action)
                if not state in Closed.keys():
                    if not state in Frontier.keys(): # (NOT IN OPEN OR CLOSED)
                        Frontier[state] = (new_node.f, state, new_node)
                    elif h_weight < 1: # (IN OPEN)
                        old_node = Frontier[state][2]
                        if new_node.g < old_node.g:
                            Frontier.update({state: (new_node.f, state, new_node)})
                elif h_weight < 1: # (IN OCLOSED)
                    old_node = Closed[state]
                    if new_node.g < old_node.g:
                        Frontier[state] = (new_node.f, state, new_node)
                        del Closed[state]

        return None, None, None 


class AStarAgent():

    def __init__(self):
        self.env = None

    def search(self, env: HaifaEnv) -> Tuple[List[int], float, int]:
        WAstar_agent = WeightedAStarAgent()
        return WAstar_agent.search(env, 0.5)

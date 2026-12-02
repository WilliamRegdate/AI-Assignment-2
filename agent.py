""" agent.py

Contains the Agent class

"""
from abc import ABC, abstractmethod
import random

class Agent(ABC):
    """ Class to represent the agents (e.g. Pacmen and Ghosts) within the world """    
    
    def __init__(self, world, pose, direction):
        self.world = world
        self.pose = pose
        
        self.direction = direction
        self.plan = []  # queue of Directions produced by a search
        
        self.visible = True # Pacmen become invisble when they die. Ghost become invisible after eating a Pacman. 
        self.amount_eaten = 0 # Number of pellets or number of pacmen that have been eaten by this agent.
      
    @abstractmethod
    def find_next_heading(self):
        """ Sets self.direction to the direction the agent should move in"""
        pass

    @abstractmethod
    def eat(self):
        """ All agents need to eat but they eat different items """
        pass

    
    def select_random_heading(self):    
        """ returns a random traversable direction """    
        return random.choice(self.world.get_actions(self.pose))
    
    def move_forward(self):
        """ moves the agent forwards by one grid square 
            If the grid location contains a wall, the agent stays still.
        """   
        self.pose = self.world.get_successor_state(self.pose, self.direction, not self.visible)     

    #--------
    # Pathfinding

    def a_star(self, goal_test, heuristic=None, step_cost=None, start=None):
        """ Generic A* search over the world grid. """
        if start is None:
            start = self.pose
        if heuristic is None:
            heuristic = lambda pose: 0
        if step_cost is None:
            step_cost = lambda pose: 0

        key = lambda pose: (pose.x, pose.y)

        open_list = [(start, 0)]        # (pose, g)
        best_g = {key(start): 0}
        came_from = {key(start): None}  # key -> (previous key, direction taken)

        while open_list:
            best = min(open_list, key=lambda item: item[1] + heuristic(item[0]))
            open_list.remove(best)
            current, g = best
            current_key = key(current)

            if goal_test(current):
                return self._reconstruct_path(came_from, current_key)

            if g > best_g[current_key]:
                continue

            for direction in self.world.get_actions(current):
                nxt = self.world.get_successor_state(current, direction, False)
                nxt_key = key(nxt)
                new_g = g + 1 + step_cost(nxt)   # 1 per move + any penalty

                if new_g < best_g.get(nxt_key, float("inf")):
                    best_g[nxt_key] = new_g
                    came_from[nxt_key] = (current_key, direction)
                    open_list.append((nxt, new_g))

        return []  # no path

    @staticmethod
    def _reconstruct_path(came_from, goal_key):
        """ Walks back from the goal to build the list of Directions """
        plan = []
        node = goal_key
        while came_from[node] is not None:
            node, direction = came_from[node]
            plan.append(direction)
        plan.reverse()
        return plan

    @staticmethod
    def manhattan_distance(a, b):
        """ Manhattan distance between two Poses """
        return abs(a.x - b.x) + abs(a.y - b.y)
 
    #--------
    # Getters and setters
    
    def get_pose(self):
        return self.pose
        
    def get_direction(self):
        return self.direction
    
    def is_visible(self):
        return self.visible
    #-------


    # End of Agent class
#=============================
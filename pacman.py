""" pacman.py

Contains the Pacman class
"""

from config import Mode, MAX_LIVES, GHOST_RADIUS, GHOST_WEIGHT
from agent import Agent


class Pacman(Agent):
    """ Class to represent the Pacman agent """
    
    def __init__(self, world, pose, direction, mode):
        super().__init__(world, pose, direction)
        
        self.mode = mode
        
        self.lives = MAX_LIVES 

    def find_next_heading(self):   
        """ Sets the direction the pacman should head in """
        if self.mode == Mode.RANDOM:   
            self.direction = self.select_random_heading()

        elif self.mode == Mode.ASTAR:
            if not self.plan:
                self.plan = self.path_to_nearest_pellet()

        elif self.mode == Mode.ASTAR_AVOIDANCE:
            self.plan = self.avoidance_path_to_nearest_pellet()
            if self.plan:
                self.direction = self.plan.pop(0)

    def path_to_nearest_pellet(self):
        """ A* to the closest pellet by path length """
        targets = [p for p in self.world.get_pellets() if p != self.pose]
        if not targets:
            return []

        target_keys = {(p.x, p.y) for p in targets}
        goal_test = lambda pose: (pose.x, pose.y) in target_keys
        heuristic = lambda pose: min(self.manhattan_distance(pose, p) for p in targets)

        return self.a_star(goal_test, heuristic)

    def avoidance_path_to_nearest_pellet(self):
        """ A* to the closest pellet, avoid ghosts """
        targets = [p for p in self.world.get_pellets() if p != self.pose]
        if not targets:
            return []

        target_keys = {(p.x, p.y) for p in targets}
        goal_test = lambda pose: (pose.x, pose.y) in target_keys
        heuristic = lambda pose: min(self.manhattan_distance(pose, p) for p in targets)

        return self.a_star(goal_test, heuristic, step_cost=self.total_step_cost)

    def total_step_cost(self, pose):
        """ Sum of all the penalties for entering this pose """
        return self.ghost_penalty(pose)

    def ghost_penalty(self, pose):
        """ Calculates a ghost penalty based on ghost positions """
        penalty = 0
        for ghost in self.world.get_ghosts():
            if not ghost.is_visible():
                continue
            d = self.manhattan_distance(pose, ghost.pose)
            if d <= GHOST_RADIUS:
                penalty += (GHOST_RADIUS - d + 1) * GHOST_WEIGHT
        return penalty
    
    def eat(self):
        """ Pacman eats a pellet :) """
        if self.is_alive() and self.world.remove_pellet_at_location(self.pose):
            self.amount_eaten = self.amount_eaten + 1
    
    
    def captured(self):
        """ A ghost ate Pacman :(  """
        self.lives = self.lives - 1
        if self.lives <= 0:
            self.visible = False
    
    
    def is_alive(self):
        """ Returns true if pacman has lives remaining """
        return self.lives > 0
           
    # End of Pacman class
#=========================
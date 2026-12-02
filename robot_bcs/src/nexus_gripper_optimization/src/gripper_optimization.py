#!/usr/bin/env python
import rospy
import actionlib
import numpy as np
import matplotlib as mpl
import matplotlib.pyplot as plt
import matplotlib.patches as patches
from mpl_toolkits.mplot3d import Axes3D
import scipy.optimize as optimize
import time
from nexus_action_service_definition.msg import GripperOptimizationAction, GripperOptimizationResult
import pso
from dynamic_reconfigure.server import Server
from nexus_gripper_optimization.cfg import paramsConfig

#grip length is HALF the real length of the gripper
#grip width is HALF the real width of the gripper
#length is along the X, and width is along the Y
#So Gripper Rotation at 0,0 needs to be oriented properly

class GripperOptimization:
    def __init__(self):
        
        self.rotation = rospy.get_param("~include_rotation", True)

        # Hyperparameters 
        self.max_try = rospy.get_param("~max_try", 5) 
        step_coef = rospy.get_param("~step_coeff", 2)

        self.limit = [-0.4, 0.4,  -0.4 ,0.4]  # [minX, maxX, minY, maxY] 
        self.step = step_coef*min(self.limit[1]-self.limit[0],self.limit[3]-self.limit[2])  # step size for optimization
        
        self.grip_length = rospy.get_param("grip_length", 0.1)
        self.grip_width_max = rospy.get_param("~grip_width_max", 0.02)
        self.grip_width_min = rospy.get_param("~grip_width_min", 0.02)
        
        self.visualize_result = rospy.get_param("~visualize", True)

        self.l_crops = 0
        self.l_weeds = 0

        self.no_optimization = False

        self.margin = rospy.get_param("~margin", 1.0)
        
        self.dyn_conf_srv = Server(paramsConfig, self.dyn_cb)

        self._result = GripperOptimizationResult()

        self._as = actionlib.SimpleActionServer("gripper_optimize", GripperOptimizationAction, execute_cb=self.execute_cb, auto_start = False)
        self._as.start()

    def dyn_cb(self, config, level):
        self.margin = config.margin
        return config

    def weed_cost(self, gxyt):
        weed_costs = self.double_parabola_cost(gxyt[0:3], self.weed_neighbors, self.grip_length, self.grip_width_max)
        
        inside_weeds_costs = []
        for w in weed_costs:
            if w<=2:  # if the weed is inside the rectangle
                inside_weeds_costs.append(w)

        np_inside_weeds_costs = np.array(inside_weeds_costs)

        if np.size(np_inside_weeds_costs,0)!=0:
            cost = sum(np_inside_weeds_costs)/(np.size(np_inside_weeds_costs,0)**2)
        else:
            cost = sum(weed_costs)
        
        return cost

    def weed_constraint(self, gxyt):
        weed = np.array([self.currentWeed[0:2]])
        return 2 - (self.double_parabola_cost(gxyt[0:3], weed, self.grip_length, self.grip_width_max))
        
    def crop_cost(self, gxyt):
        return self.double_parabola_cost(gxyt[0:3], self.crop_neighbors, self.grip_length*self.margin, self.grip_width_max*self.margin) - 2
        
    def gripper_constraint(self,gxyt):
        return gxyt[0]

    @staticmethod
    def double_parabola_cost(xyt, points, a, b):

        if not len(points):
            return [1]
        
        x = xyt[0]
        y = xyt[1]

        if np.size(xyt,0)==3: 
            t = xyt[2] 
            px = points[:,0] - x
            py = points[:,1] - y
            pxr = np.cos(t)*px-np.sin(t)*py
            pyr = np.sin(t)*px+np.cos(t)*py
            res_x = ((pxr) / a) ** 2 
            res_y = ((pyr) / b) ** 2
        else:   
            pxr = points[:,0] 
            pyr = points[:,1]
            res_x = ((x - pxr) / a) ** 2 
            res_y = ((y - pyr) / b) ** 2 

        max_res = np.maximum(res_x,res_y)
        return max_res + 1  # this value is between 2 and inf

    def pso_cost(self,gxyt):
        cost = self.weed_cost(gxyt) 

        if self.l_crops!=0:
            crop_cost = self.crop_cost(gxyt)
            if min(crop_cost) < 0: cost*=100000

        weed_constraint = self.weed_constraint(gxyt)

        if weed_constraint < 0:
            cost*=100000

        return cost

    def pso_optimizer(self,initial_guess):
        # Set limit to explore
        Var_Min = [initial_guess[0]-self.grip_length/2,initial_guess[1]-self.grip_length/2]#TODO make divisions by two in constructor
        Var_Max = [initial_guess[0]+self.grip_length/2,initial_guess[1]+self.grip_length/2]
        Var_Size = 3 
        if (self.rotation):
            Var_Min.append(-np.pi/2)
            Var_Max.append(np.pi/2)
        else:
            Var_Min.append(self.rotationAngle)
            Var_Max.append(self.rotationAngle)
            
        pso_opt = pso.pso(self.pso_cost, Var_Size, Var_Min, Var_Max,Max_It=5,n_Pop = 20,phi_1 = 2.05,phi_2 = 2.05)
        
        for k in range(self.max_try): 
            pso_opt.init()
            res = pso_opt.run()

            if (self.l_crops!=0 and min(self.crop_cost(res.x)) < 0) or self.weed_constraint(res.x) < 0:
                res.success = 0
                #print("FAILED")
            else:
                break

        return res

    def cobyla_optimizer(self, initial_guess):
        
        if self.l_weeds:
            const_weed = optimize.NonlinearConstraint(self.weed_constraint, 0, np.inf)
        
        if self.l_crops:
            const_crop = optimize.NonlinearConstraint(self.crop_cost, 0, np.inf)
        
        constraints = []
        if self.l_weeds: constraints.append(const_weed)
        if self.l_crops: constraints.append(const_crop)
        
        #const_crop = optimize.NonlinearConstraint(self.crop_cost, 0, np.inf)
        #constraints = [const_weed,const_crop]
        
        #cons = ({'type': 'ineq', 'fun': self.weed_constraint},{'type': 'ineq', 'fun': self.crop_cost})
        
        for k in range(self.max_try):           
            res = optimize.minimize(self.weed_cost, initial_guess, method='COBYLA',
                            constraints=cons,
                            options={'disp':False, 'maxiter':100,'rhobeg': self.step*(k+1)})
            if res.success==1:
                break

        return res

    def getEnclosedWeeds(self, result):
        ids = []
        for k in range(self.l_weeds):
            weed = self.weed_neighbors[k]
            
            cost = self.double_parabola_cost(result[:], np.array([weed.tolist()]), self.grip_length, self.grip_width_max)
            
            if cost <=2:
                ids.append(self.weed_ids[k])

        return ids

    def execute_cb(self, goal):
        
        self.currentWeed = np.array(goal.target_weed.array)
        self.weed_neighbors = np.array([[i.array[0], i.array[1]] for i in goal.weed_neighbors.arrays])
        self.crop_neighbors = np.array([[i.array[0], i.array[1]] for i in goal.crop_neighbors.arrays])
        self.weed_ids = np.array(goal.weed_neighbor_ids)
        self.no_optimization = goal.no_optimization
        self.rotation = goal.rotation

        self.l_weeds = len(self.weed_neighbors)
        self.l_crops = len(self.crop_neighbors)

        if not self.rotation:
            self.rotationAngle = goal.rotation_angle

        #todo dont call this is this condition exists
        if (self.l_weeds == 1 and self.l_crops == 0):
            self._result.ids = self.getEnclosedWeeds(self.currentWeed)   
            self._result.x = self.currentWeed[0]
            self._result.y = self.currentWeed[1]
            self._result.t = 0        
            if self.rotation:
                self._result.t = 0
            else:
                self._result.t = self.rotationAngle
            self._result.success = True
            self._as.set_succeeded(self._result)
            if (self.visualize_result): self.visualize(self.currentWeed)
            return

        if (self.no_optimization):
            self.rotation = False
            self.rotationAngle = goal.rotation_angle
            if goal.crop_consideration:
                cost_crop = self.crop_cost(self.currentWeed)            
            self._result.ids = self.getEnclosedWeeds(self.currentWeed)   
            self._result.x = self.currentWeed[0]
            self._result.y = self.currentWeed[1]
            self._result.t = self.rotationAngle

            if goal.crop_consideration:
                if min(cost_crop) < 0:
                    self._result.success = False
                else:
                    self._result.success = True
            else:
                self._result.success = True
            
            self._as.set_succeeded(self._result)
            if (self.visualize_result): self.visualize(self.currentWeed)
            return

        if self.l_weeds==0:
            rospy.logerr('Weed neighbors should have at least one member, i.e., target weed')
            self._as.set_succeeded(False)
            return 

        if len(self.weed_ids) == 0:
            rospy.logerr('Weed ids cannot be empty')
            self._as.set_succeeded(False)
            return 
        
        if len(self.currentWeed)==0:
            rospy.logerr('Target weed is missing')
            self._as.set_succeeded(False)
            return 

        initial_guess = self.currentWeed
        if self.rotation: initial_guess = np.append(initial_guess,0)                
        
        t = time.time()
        #res = self.cobyla_optimizer(initial_guess)
        res = self.pso_optimizer(initial_guess)
        e = time.time()

        print("elapsed time: ", e-t)
        #print(res.x)

        if res.success!=1:
            self._result.success = False
            self._as.set_aborted(self._result)
        else:
            self._result.success = True

            self._result.x = res.x[0]
            self._result.y = res.x[1]

            if self.rotation:
                self._result.t = -res.x[2]
            else:
                self._result.t = self.rotationAngle

            self._result.ids = self.getEnclosedWeeds(res.x)

            self._as.set_succeeded(self._result)
        
        if (self.visualize_result): self.visualize(res.x)
        
        return

    def visualize(self,rect):
        if self.rotation:
            gxyt = np.array([self.grip_width_max, rect[0], rect[1], rect[2]])
        else:
            gxyt = np.array([self.grip_width_max, rect[0], rect[1], self.rotationAngle])

        self.display(gxyt, self.getEnclosedWeeds(rect), self._result.success)

    def display(self, gxyt, inclosed_ids, success):
        
        fig = plt.figure()
        ax = fig.add_subplot(111)
        ax.set_aspect('equal', adjustable='box')

        for i in range(self.l_crops):
            xy = self.crop_neighbors[i]
            plt.plot(xy[0],xy[1], 'go')         
            
        for i in range(self.l_weeds):    
            xy = self.weed_neighbors[i]   
            
            if self.weed_ids[i] in inclosed_ids:
                plt.plot(xy[0],xy[1], 'gx')           
            else:
                plt.plot(xy[0],xy[1], 'rx')  

        if not success:
            plt.plot(self.currentWeed[0],self.currentWeed[1], 'yx') 
        else:
            plt.plot(self.currentWeed[0],self.currentWeed[1], 'bx')           

        g = gxyt[0]
        x = gxyt[1]
        y = gxyt[2]
        
        plt.plot(x,y, 'b.') 

        # if self.rotation: 
        theta = -gxyt[3]
        rect = patches.Rectangle((0,0),self.grip_length*2,g*2, angle = theta *180/np.pi, linewidth=1,edgecolor='b',facecolor='none')

        xcr = np.cos(theta) * self.grip_length - np.sin(theta) * g
        ycr = np.sin(theta) * self.grip_length + np.cos(theta) * g
        xt = x - xcr
        yt = y - ycr

        rect.set_xy((xt,yt))
        # else:
        #     rect = patches.Rectangle((x-self.grip_length, y-g),self.grip_length*2,g*2,linewidth=1,edgecolor='b',facecolor='none')
  
        ax.add_patch(rect)
    
        plt.axis(self.limit) 
        plt.show()


def main():
    rospy.init_node('gripper_optimizer')
    g = GripperOptimization()
    #double_parabola_cost(xyt, points, a, b) a-> length b-> width
    rospy.spin()
    
if __name__ == "__main__":
    main()

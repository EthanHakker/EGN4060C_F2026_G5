#!/usr/bin/env python3
"""
Test of mapping and navigation
"""

import tkinter as tk


import rclpy.time
import rclpy.duration
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from tf2_ros import Buffer, TransformListener, TransformException
from math import atan2, sqrt, radians, degrees
from nav_msgs.msg import Path
from std_msgs.msg import Bool
#from scipy.spatial.transform import Rotation

import math, struct, sys, time, zlib
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import CameraInfo, Image, JointState, LaserScan
from custom_interface.msg import RobotPose
from std_msgs.msg import Float64

import numpy as np
import tensorflow as tf

from cv_bridge import CvBridge

import cv2


def ros_image_to_rgb224(msg: Image, bridge: CvBridge) -> np.ndarray:
    """
    Convert a ROS Image message (640x480, bgr8) into a
    (224, 224, 3) RGB NumPy array.

    Processing:
        1. Convert ROS Image to OpenCV BGR image.
        2. Center crop to 480x480.
        3. Resize to 224x224 using nearest-neighbor interpolation.
        4. Convert BGR to RGB.

    Args:
        msg: ROS sensor_msgs/msg/Image message.
        bridge: Initialized CvBridge instance.

    Returns:
        np.ndarray: RGB image with shape (224, 224, 3).
    """

    # Convert ROS image to OpenCV BGR image
    bgr_image = bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")

    # Center crop: 480x640 -> 480x480
    height, width = bgr_image.shape[:2]

    x_start = (width - 480) // 2
    cropped = bgr_image[:, x_start:x_start + 480]

    # Resize using nearest-neighbor pixel selection
    resized = cv2.resize(
        cropped,
        (224, 224),
        interpolation=cv2.INTER_NEAREST
    )

    # Convert BGR to RGB
    rgb_image = cv2.cvtColor(resized, cv2.COLOR_BGR2RGB)

    return rgb_image




EXPECTED_JOINTS = {"front_left_wheel_joint", "front_right_wheel_joint", "rear_left_wheel_joint",
                   "rear_right_wheel_joint", "camera_pan_joint"}

# ---------- Neural Network ---------- #

MODEL_PATH = "hsr_ws/src/hsr_description/scripts/efficientnet_lite_int8.tflite" # !!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!set the model path!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!

# Must match the class order printed by train_data.class_names
CLASS_NAMES = ["none", "person"]

interpreter = tf.lite.Interpreter(model_path=MODEL_PATH)
interpreter.allocate_tensors()

input_details = interpreter.get_input_details()
output_details = interpreter.get_output_details()

input_index = input_details[0]["index"]
output_index = output_details[0]["index"]

input_scale, input_zero_point = input_details[0]["quantization"]
output_scale, output_zero_point = output_details[0]["quantization"]

print("Model loaded successfully!")
print("Input shape:", input_details[0]["shape"])
print("Input dtype:", input_details[0]["dtype"])
print("Output shape:", output_details[0]["shape"])
print("Output dtype:", output_details[0]["dtype"])

def forward_pass(image_array):

    # Convert input to NumPy array
    image = np.array(image_array, dtype=np.float32)

    # Ensure correct shape: (1, 224, 224, 3)
    if image.shape == (224, 224, 3):
        image = np.expand_dims(image, axis=0)

    if image.shape != (1, 224, 224, 3):
        raise ValueError(
            f"Expected shape (224, 224, 3) or "
            f"(1, 224, 224, 3), got {image.shape}"
        )

    # Quantize input to INT8
    if input_details[0]["dtype"] == np.int8:
        image = np.round(image / input_scale + input_zero_point)
        image = np.clip(image, -128, 127).astype(np.int8)

    elif input_details[0]["dtype"] == np.uint8:
        image = np.round(image / input_scale + input_zero_point)
        image = np.clip(image, 0, 255).astype(np.uint8)

    else:
        image = image.astype(input_details[0]["dtype"])

    # Set input tensor
    interpreter.set_tensor(input_index, image)

    # Run forward pass
    interpreter.invoke()

    # Retrieve output
    output = interpreter.get_tensor(output_index)

    # Dequantize output
    if output_details[0]["dtype"] in (np.int8, np.uint8):
        output = (
            output.astype(np.float32) - output_zero_point
        ) * output_scale

    # Extract probabilities
    probabilities = output[0]

    # Get predicted class
    predicted_index = np.argmax(probabilities)
    predicted_class = CLASS_NAMES[predicted_index]
    confidence = probabilities[predicted_index]

    return predicted_index #predicted_class, confidence, probabilities






# ------------ mapping and navigation ------------ #
root = tk.Tk()
root.geometry('800x800')
root.title('Canvas Demo')

window_size = 750
cv = tk.Canvas(root, width=window_size, height=window_size, bg='white')
cv.pack(anchor=tk.CENTER, expand=True)

size = 10
detail = 6
grid = [[0 for n in range(size*detail)] for m in range(size*detail)]
dt = 1
t=0
remap = 0

usize = window_size/(size*detail)

vis_grid = [[cv.create_rectangle(n*usize, m*usize, (n+1)*usize, (m+1)*usize, fill='black', tags="back") for n in range(size*detail)] for m in range(size*detail)]


class A_node:
    def __init__(self, x, y, parent, g, h):
        self.x = x
        self.y = y
        self.parent = parent
        self.h = h
        self.g = g
        self.line = None #cv.create_line((x+0.5)*usize, (y+0.5)*usize, (x+0.5)*usize, (y+0.5)*usize, fill='blue', width=1, tags="front")

    def path(self):
        if self.parent==None: return [[self.x,self.y]]
        cv.create_line((self.x+0.5)*usize, (self.y+0.5)*usize, (self.parent.x+0.5)*usize, (self.parent.y+0.5)*usize, fill='green', width=3, tags="front")
        return self.parent.path() + [[self.x,self.y]]

def h(dx,dy):
    return math.sqrt(2)*min(abs(dx),abs(dy))+abs(dx-dy)

map_arr = [[0 for n in range(size*detail)] for m in range(size*detail)]
nav_arr = [[0 for n in range(size*detail)] for m in range(size*detail)]



class robot:
    def __init__(self, ID, x, y, orientation, vision, node, tf_buffer):
        self.ID = ID
        self.x = x
        self.y = y
        self.o = orientation
        self.o_true = 0
        self.vision = vision
        self.node = node
        self.v = 0.0
        self.t_r = 0
        self.pth = []
        self.nd = 0
        self.buf = tf_buffer
        
        self.mode = 0
        self.dest = [0.0,0.0]
        self.done = False
        self.map_arr = map_arr #[[0 for n in range(size)] for m in range(size)]
        self.nav_arr = nav_arr #[[0 for n in range(size)] for m in range(size)]
        self.points = [((x+0.5)*usize, (y+0.5)*usize),
            ((x+1.5)*usize, (y+0.5)*usize),
            ((x+1.5)*usize, (y+1.5)*usize),
            ((x+1)*usize, (y+2.0)*usize),
            ((x+1.5)*usize, (y+1.5)*usize)]
        self.shape = cv.create_polygon(self.points,fill='blue',tags="front")

    def compute_shape(self):
        x = self.x*detail+0.5
        y = self.y*detail+0.5
        o = self.o_true
        self.points = [((x+0.5*math.sin(o)-0.5*math.cos(o))*usize, (y-0.5*math.sin(o)-0.5*math.cos(o))*usize),
            ((x-0.5*math.sin(o)-0.5*math.cos(o))*usize, (y-0.5*math.sin(o)+0.5*math.cos(o))*usize),
            ((x-0.5*math.sin(o)+0.5*math.cos(o))*usize, (y+0.5*math.sin(o)+0.5*math.cos(o))*usize),
            ((x+1.0*math.cos(o))*usize, (y+1.0*math.sin(o))*usize),
            ((x+0.5*math.sin(o)+0.5*math.cos(o))*usize, (y+0.5*math.sin(o)-0.5*math.cos(o))*usize)]
        cv.coords(self.shape, self.points)
    '''
    def get_pos(self):
        try:
            t = self.node.tf_buffer.lookup_transform( 'map', 'base_link', rclpy.time.Time(), timeout=rclpy.duration.Duration(seconds=0.2))

            self.x = t.transform.translation.x + 0.5*size
            self.y = t.transform.translation.y + 0.5*size

            q = t.transform.rotation
            self.o_true = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_euler('zyx',degrees=False)[0]
            #return [x, y, yaw_rad]
        except TransformException as ex:
            self.node.get_logger().warn(f'Could not get transform: {ex}')
            #return None
    '''

    def forward(self, du, v):
        global t
        self.t_r = int(du/v)
        self.v = v
        tw = Twist()
        tw.angular.z = 0.0
        tw.linear.x = self.v
        self.node.spin_for((du)/v, during=lambda: self.node.cmd.publish(tw))
        self.v = 0.0
        tw.linear.x = self.v
        self.node.spin_for(1.5, during=lambda: self.node.cmd.publish(tw))

    def lookat(self, x, y):
        if self.x==x and self.y==y: return
        if x==self.x:
            if y<self.y: self.o = -0.5*math.pi
            else: self.o = 0.5*math.pi
        elif x<self.x: self.o = math.atan((y-self.y)/(x-self.x))+math.pi
        else: self.o = (math.atan((y-self.y)/(x-self.x)))
        self.o = self.o%(2.0*math.pi)
        print("angle: ", self.o)

        #self.get_pos()
        o0 = self.node.last["/odom"]
        self.x, self.y = o0.pose.pose.position.x+10.0, o0.pose.pose.position.y+10.0
        self.o_true = (yaw_of(self.node.last["/odom"]))%(2.0*math.pi)
        d_o = ((self.o-self.o_true)%(2.0*math.pi))
        if d_o>math.pi: d_o-=2.0*math.pi

        tw = Twist()
        if abs(d_o)>0.05:
            print("turning - d_o: ", d_o)
            while abs(d_o)>0.1:
                tw.angular.z = d_o/abs(d_o)
                tw.linear.x = 0.0
                #n.cmd.publish(tw)
                self.node.spin_for(0.05, during=lambda: self.node.cmd.publish(tw))
                #self.get_pos()
                self.o_true = (yaw_of(self.node.last["/odom"]))%(2.0*math.pi)
                d_o = ((self.o-self.o_true)%(2.0*math.pi))
                if d_o>math.pi: d_o-=2.0*math.pi
            print("stopping spin")
            self.node.spin_for(1.5, during=lambda: self.node.cmd.publish(Twist()))
        
        
    def goto(self, x, y):
        print("start: ", self.x, ", ", self.y)
        print("end:   ", x/detail, ", ", y/detail)
        du = math.sqrt(math.pow(x/detail-self.x,2)+math.pow(y/detail-self.y,2))
        print("dist: ", du)
        
        self.lookat(x/detail,y/detail)
        d = self.dist()
        #if d+0.4<du:
        #    self.nd = 0
        #    return
        
        self.forward(du,0.1)
        

    def map_dist(self, du, o):
        x = int((self.x+math.cos(self.o_true+o)*du)*detail)
        y = int((self.y+math.sin(self.o_true+o)*du)*detail)
        if x<0 or x>=size*detail or y<0 or y>=size*detail: return -1
        return self.map_arr[x][y]

    def nav_dist(self, du, o):
        x = int((self.x+math.cos(self.o_true+o)*du)*detail)
        y = int((self.y+math.sin(self.o_true+o)*du)*detail)
        if x<0 or x>=size*detail or y<0 or y>=size*detail: return -1
        return self.nav_arr[x][y]

    def map_add(self, du, o, val):
        x = int((self.x+math.cos(self.o_true+o)*du)*detail)
        y = int((self.y+math.sin(self.o_true+o)*du)*detail)
        if x<0 or x>=size*detail or y<0 or y>=size*detail: return
        self.map_arr[x][y] = val
    
    def dist(self, o=0):
        #for n in range(self.vision*5):
        #    if self.val_dist(n*0.2,o)==1: return n*0.2
        #return 0
        s = self.node.last["/scan"]
        dist = s.ranges[int(math.degrees((o-math.pi)%(2*math.pi)))]
        if dist>self.vision or dist<0.3: return 0.0
        return dist

    def map_area(self):
        for theta in range(360):
            if True: #not (theta<=20 and theta>=16):
                rad = (theta)*math.pi/180
                curD = self.dist(theta*math.pi/180) #self.dist(self.o_true+(theta+0)*math.pi/180)
                #print("dist at",theta,"is: ",curD)
                for n in range(int(curD*detail)):
                    map_val = self.map_dist(n/detail,rad)
                    if map_val==-1: break
                    temp_val = 0
                    if n==int(curD*detail)-1: temp_val = 1
                    
                    if map_val==0:
                        if temp_val==0: self.map_add(n/detail,rad, 1)
                        else:
                            self.map_add(n/detail,rad, 2)
                            break
                    else:
                        if temp_val!=0:
                            self.map_add(n/detail,rad, map_val+1)
                            break
                if theta%45 == 0:
                    th30 = ((rad+math.pi)%(2.0*math.pi))-math.pi
                    self.node.spin_for(4.0, during=lambda: self.node.pan.publish(Float64(data=(th30))))
            
                    im = self.node.last["/camera/image_raw"]

                    bridge = CvBridge()

                    pim = ros_image_to_rgb224(im, bridge)
                    
                    cnn_out = forward_pass(pim)

                    if cnn_out==0: print("no one found")
                    else: print("person found at pos: (",self.x-0.5*size,", ",self.y-0.5*size,") at angle: ", self.o_true+rad)
            
                
        #cv.update()
        '''
        self.o = (self.o+math.pi)%(2.0*math.pi)
        self.o_true = yaw_of(self.node.last["/odom"])
        d_o = ((self.o-self.o_true)%(2.0*math.pi))
        if d_o>math.pi: d_o-=2.0*math.pi

        tw = Twist()
        if abs(d_o)>0.1:
            print("turning - d_o: ", d_o)
            while abs(d_o)>0.1:
                tw.angular.z = d_o/abs(d_o)
                tw.linear.x = 0.0
                #n.cmd.publish(tw)
                self.node.spin_for(0.05, during=lambda: self.node.cmd.publish(tw))
                self.o_true = yaw_of(self.node.last["/odom"])
                d_o = ((self.o-self.o_true)%(2.0*math.pi))
                if d_o>math.pi: d_o-=2.0*math.pi
            print("stopping spin")
            self.node.spin_for(1.5, during=lambda: self.node.cmd.publish(Twist()))
        self.o_true = yaw_of(self.node.last["/odom"])
        
            
        for theta in range(360):
            if True: #not (theta<=20 and theta>=16):
                rad = (theta)*math.pi/180
                curD = self.dist(self.o_true+(theta+0)*math.pi/180)
                #print("dist at",theta,"is: ",curD)
                for n in range(int(curD*detail)):
                    map_val = self.map_dist(n/detail,rad)
                    if map_val==-1: break
                    temp_val = 0
                    if n==int(curD*detail)-1: temp_val = 1
                    
                    if map_val==0:
                        if temp_val==0: self.map_add(n/detail,rad, 1)
                        else:
                            self.map_add(n/detail,rad, 2)
                            break
                    else:
                        if temp_val!=0:
                            self.map_add(n/detail,rad, map_val+1)
                            break
        '''
    
    def update_nav(self):
        for n in range(int(self.vision*2*detail)):
            X = int(self.x-self.vision+n)
            if X>=0 and X<size*detail:
                for m in range(int(self.vision*2*detail)):
                    Y = int(self.y-self.vision+m)
                    if Y>=0 and Y<size*detail:
                        map_val = self.map_arr[X][Y]
                        nav_val = self.nav_arr[X][Y]
                        if map_val==1 and nav_val==0:
                            self.nav_arr[X][Y] = 1
                            cv.itemconfig(vis_grid[Y][X],fill='white')
                        elif map_val>3:
                            for a in range(5):
                                for b in range(5):
                                    if abs(a-2)+abs(b-2)<=2:
                                        A=int(max(0,min(size*detail-1,X+a-2)))
                                        B=int(max(0,min(size*detail-1,Y+b-2)))
                                        self.nav_arr[A][B] = -1
                                        cv.itemconfig(vis_grid[B][A],fill='red')


    def find(self):
        s = 1
        x = round(self.x*detail+math.cos(self.o_true)*5)
        y = round(self.y*detail+math.sin(self.o_true)*5)
        while s<size*detail:
            X = max(1,min(size*detail-2,x+s))
            Y = max(1,min(size*detail-2,y))
            if self.nav_arr[X][Y]==0 and self.closest(X, Y): return [X,Y]
            X = max(1,min(size*detail-2,x-s))
            Y = max(1,min(size*detail-2,y))
            if self.nav_arr[X][Y]==0 and self.closest(X, Y): return [X,Y]
            X = max(1,min(size*detail-2,x))
            Y = max(1,min(size*detail-2,y+s))
            if self.nav_arr[X][Y]==0 and self.closest(X, Y): return [X,Y]
            X = max(1,min(size*detail-2,x))
            Y = max(1,min(size*detail-2,y-s))
            if self.nav_arr[X][Y]==0 and self.closest(X, Y): return [X,Y]
            for n in range(s-1):
                X = max(1,min(size*detail-2,x-s+n+1))
                Y = max(1,min(size*detail-2,y+n+1))
                if self.nav_arr[X][Y]==0 and self.closest(X, Y): return [X,Y]
                X = max(1,min(size*detail-2,x-s+n+1))
                Y = max(1,min(size*detail-2,y-n-1))
                if self.nav_arr[X][Y]==0 and self.closest(X, Y): return [X,Y]
                X = max(1,min(size*detail-2,x+s-n-1))
                Y = max(1,min(size*detail-2,y+n+1))
                if self.nav_arr[X][Y]==0 and self.closest(X, Y): return [X,Y]
                X = max(1,min(size*detail-2,x+s-n-1))
                Y = max(1,min(size*detail-2,y-n-1))
                if self.nav_arr[X][Y]==0 and self.closest(X, Y): return [X,Y]
            s+=1
        s=1
        while s<size*detail:
            X = max(1,min(size*detail-2,x+s))
            Y = max(1,min(size*detail-2,y))
            if self.nav_arr[X][Y]==0: return [X,Y]
            X = max(1,min(size*detail-2,x-s))
            Y = max(1,min(size*detail-2,y))
            if self.nav_arr[X][Y]==0: return [X,Y]
            X = max(1,min(size*detail-2,x))
            Y = max(1,min(size*detail-2,y+s))
            if self.nav_arr[X][Y]==0: return [X,Y]
            X = max(1,min(size*detail-2,x))
            Y = max(1,min(size*detail-2,y-s))
            if self.nav_arr[X][Y]==0: return [X,Y]
            for n in range(s-1):
                X = max(1,min(size*detail-2,x-s+n+1))
                Y = max(1,min(size*detail-2,y+n+1))
                if self.nav_arr[X][Y]==0: return [X,Y]
                X = max(1,min(size*detail-2,x-s+n+1))
                Y = max(1,min(size*detail-2,y-n-1))
                if self.nav_arr[X][Y]==0: return [X,Y]
                X = max(1,min(size*detail-2,x+s-n-1))
                Y = max(1,min(size*detail-2,y+n+1))
                if self.nav_arr[X][Y]==0: return [X,Y]
                X = max(1,min(size*detail-2,x+s-n-1))
                Y = max(1,min(size*detail-2,y-n-1))
                if self.nav_arr[X][Y]==0: return [X,Y]
            s+=1
        #print("no more")
        return [-1,-1]

    def closest(self, x, y):
        if True: return True
        choose = True
        d = h(x-self.x, y-self.y)
        for R in Rs:
            if h(x-R.x, y-R.y)<d: choose = False
        return choose

    def A_star(self, x1, y1):
        #time_arr = [0, 0, 0, 0]
        if x1<0 or y1<0: return [[x0, y0]]
        ni=1
        x0 = round(self.x*detail)
        y0 = round(self.y*detail)
        opn = [A_node(x0,y0,None, 0, h(x1-x0,y1-y0))]
        clsd = []
        while len(opn)!=0:
            #t0 = time.time()
            cur = opn[0]
            N = 0
            M = size*size*detail*detail
            for n in range(len(opn)):
                if (opn[n].h+opn[n].g)<M or ((opn[n].h+opn[n].g)==M and opn[n].h<cur.h):
                    cur = opn[n]
                    N = n
                    M = opn[n].h+opn[n].g
            clsd.append(cur)
            opn.pop(N)
            
            #time_arr[0] += time.time()-t0
            
            for a in range(3):
                for b in range(3):
                    if a!=1 or b!=1:
                        X = cur.x-1+a
                        Y = cur.y-1+b
                        if X>=0 and X<size*detail and Y>=0 and Y<size*detail:
                            if self.nav_arr[X][Y]>=0:
                                #t0 = time.time()
                                dg = 1
                                brk = 0
                                if a!=1 and b!=1: dg = math.sqrt(2)
                                for nd in opn:
                                    if X==nd.x and Y==nd.y:
                                        if cur.g+dg<nd.g:
                                            nd.parent = cur
                                            nd.g = cur.g+dg
                                            #cv.coords(nd.line, [((nd.x+0.5)*usize, (nd.y+0.5)*usize), ((cur.x+0.5)*usize, (cur.y+0.5)*usize)])
                                        brk = 1
                                        break
                                for nd in clsd:
                                    if X==nd.x and Y==nd.y:
                                        if cur.g+dg<nd.g:
                                            nd.parent = cur
                                            nd.g = cur.g+dg
                                            #cv.coords(nd.line, [((nd.x+0.5)*usize, (nd.y+0.5)*usize), ((cur.x+0.5)*usize, (cur.y+0.5)*usize)])
                                        brk = 1
                                        break
                                    
                                if brk==1: continue
                                newn = A_node(X, Y, cur, cur.g+dg, h(x1-X,y1-Y))

                                #time_arr[1] += time.time()-t0
                                #t0 = time.time()
                                
                                if (newn.x==x1 and newn.y==y1) or nav_arr[newn.x][newn.y]==0:
                                    pth = newn.path()
                                    for nd in opn:
                                        #cv.delete(nd.line)
                                        del nd
                                    for nd in clsd:
                                        #cv.delete(nd.line)
                                        del nd
                                    opn.clear()
                                    clsd.clear()
                                    #for tv in range(len(time_arr)): time_arr[tv] /= ni
                                    #print(time_arr+[ni])
                                    return pth
                                opn.append(newn)
                                #cv.coords(newn.line, [((newn.x+0.5)*usize, (newn.y+0.5)*usize), ((cur.x+0.5)*usize, (cur.y+0.5)*usize)])
                                #time_arr[2] += time.time()-t0
            #t0 = time.time()
            #time_arr[3] += time.time()-t0
            ni+=1
        print("no path")
        self.done = True
        return [[x0, y0]]

    def find_next_turn(self):
        if self.nd>=len(self.pth)-2:
            self.nd = 0
            return
        n=self.nd+1
        dif = [self.pth[n][0]-self.pth[n-1][0],self.pth[n][1]-self.pth[n-1][1]]
        while n<len(self.pth)-1:
            n+=1
            cur_dif = [self.pth[n][0]-self.pth[n-1][0],self.pth[n][1]-self.pth[n-1][1]]
            if cur_dif!=dif: break
        self.nd = n

    def map(self):
        global t
        global remap
        #t00 = time.time()
        #while 1:
        d_tr = 0
        n = self.node
        pos = n.last["/current_pose"]
        self.x = pos.world_x+0.5*size
        self.y = pos.world_y+0.5*size
        self.o_true = pos.yaw_deg*math.pi/180.0
        #o0 = n.last["/odom"]
        #self.x, self.y = o0.pose.pose.position.x+0.5*size, o0.pose.pose.position.y+0.5*size
        #self.o_true = (yaw_of(n.last["/odom"]))%(2.0*math.pi)
        #self.get_pos()
        d_o = ((self.o-self.o_true)%(2.0*math.pi))
        if d_o>math.pi: d_o-=2.0*math.pi
        #self.compute_shape()
        print("pos: x: ",self.x,", y: ",self.y)
        if self.done:
            #print("done")
            return
        if remap != 0:
            if remap == self.ID: remap = 0
            else:
                self.t_r = 0
                self.v = 0.0
                self.nd = 0
        if self.nd > 0:
            if self.nd >= len(self.pth):
                self.nd = 0
            else:
                if self.nd == len(self.pth)-1:
                    self.goto(self.pth[max(self.nd-2,0)][0],self.pth[max(self.nd-2,0)][1])
                    self.nd = 0
                else:
                    self.goto(self.pth[self.nd][0],self.pth[self.nd][1])
                    
                    self.find_next_turn()
                
                #d = self.dist()
                #dl = self.dist(-0.5*math.pi)
                #dr = self.dist(0.5*math.pi)
                #if self.nav_dist(2,0)==0:
                #    #if d!=0 and d<=3 or self.nav_dist(1,0)==0:
                #    self.t_r = 0
                #    self.v = 0.0
                #    self.nd = 0
                    
                #if self.t_r <= 0:    
                #else:
                #    d = self.dist()
                #    dl = self.dist(-0.5*math.pi)
                #    dr = self.dist(0.5*math.pi)
                #    if d!=0 and d<=3 or self.nav_dist(1,0)==0:
                #        self.t_r = 0
                #        self.v = 0.0
                #        self.nd = 0
                #    else:
                #        #self.x+= math.cos(self.o)*self.v
                #        #self.y+= math.sin(self.o)*self.v
                #        d_tr = 1
                #        #self.t_r -= 1
        else:
            if remap == 0: remap = self.ID
            self.nd = 0
            self.v = 0.0
            if self.mode==0:
                print("mapping...")
                self.map_area()
                print("area mapped")
                self.mode += 1
            elif self.mode==1:
                print("updating nav array...")
                self.update_nav()
                print("updated")
                self.mode += 1
            else:
                print("finding next destination...")
                pos = self.find()
                print("found")
                if pos==[-1,-1]:
                    self.done = True
                    return
                else:
                    self.pth = self.A_star(pos[0],pos[1])
                    self.goto(self.pth[0][0],self.pth[0][1])
                    self.nd += 1
                    self.mode = 0
                    
        pos = n.last["/current_pose"]
        self.x = pos.world_x+0.5*size
        self.y = pos.world_y+0.5*size
        self.o_true = pos.yaw_deg*math.pi/180.0
        #o0 = n.last["/odom"]
        #self.x, self.y = o0.pose.pose.position.x+0.5*size, o0.pose.pose.position.y+0.5*size
        #self.o_true = (yaw_of(n.last["/odom"]))%(2.0*math.pi)
        #self.get_pos()
        d_o = ((self.o-self.o_true)%(2.0*math.pi))
        if d_o>math.pi: d_o-=2.0*math.pi
        self.compute_shape()

        #tw = Twist()
        #if abs(d_o)>0.1:
        #    print("turning - d_o: ", d_o)
        #    while abs(d_o)>0.1:
        #        tw.angular.z = d_o/abs(d_o)
        #        tw.linear.x = 0.0
        #        #n.cmd.publish(tw)
        #        n.spin_for(0.05, during=lambda: n.cmd.publish(tw))
        #        self.o_true = yaw_of(n.last["/odom"])
        #        d_o = ((self.o-self.o_true)%(2.0*math.pi))
        #        if d_o>math.pi: d_o-=2.0*math.pi
        #    print("stopping spin")
        #    n.spin_for(1.5, during=lambda: n.cmd.publish(Twist()))
        #    
        #else:
        #    tw.angular.z = 0.0
        #    tw.linear.x = self.v
        #    self.t_r -= d_tr
        #    #n.cmd.publish(tw)
        #    n.spin_for(0.05, during=lambda: n.cmd.publish(tw))




        


# ------------ Everything else ------------ #

class Smoke(Node):
    def __init__(self):
        super().__init__("hsr_smoke_test", parameter_overrides=[
            rclpy.parameter.Parameter("use_sim_time", rclpy.Parameter.Type.BOOL, True)])
        self.last = {}
        for topic, typ, qos in [("/joint_states", JointState, 10), ("/odom", Odometry, 10),
                                ("/scan", LaserScan, qos_profile_sensor_data),
                                ("/front_range/scan", LaserScan, qos_profile_sensor_data),
                                ("/camera/image_raw", Image, qos_profile_sensor_data),
                                ("/camera/camera_info", CameraInfo, qos_profile_sensor_data),
                                ("/current_pose", RobotPose, 10)]:
            self.create_subscription(typ, topic, lambda m, t=topic: self.last.__setitem__(t, m), qos)
        self.cmd = self.create_publisher(Twist, "/cmd_vel", 10)
        self.pan = self.create_publisher(Float64, "/camera_pan/cmd_pos", 10)
        path_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL
        )
        '''
        self.path_sub = self.create_subscription(
            Path,
            '/planned_path',
            self.path_callback,
            path_qos
        )
        
        self.vel_pub = self.create_publisher(
            Twist,
            '/cmd_vel',
            qos_profile=10
        )

        self.goal_reached_pub = self.create_publisher(Bool, '/goal_reached', 10)
        self.goal_completed = True

        self.rate = self.create_rate(10)

        self.waypoints = []
        self.current_idx = 0
        self.control_timer = self.create_timer(0.05, self.control_loop)  # 20 Hz

        self.tf_buffer = Buffer()
        self.tf_listenner = TransformListener(self.tf_buffer, self)

        self.Kp_linear = 0.8
        self.Kp_angular = 1.2

    def path_callback(self, msg: Path):
        # Extract (x, y) coordinates from PoseStamped array
        self.waypoints = [
            (p.pose.position.x, p.pose.position.y) for p in msg.poses
        ]
        self.current_idx = 0
        self.goal_completed = False
        self.get_logger().info(f'Received new path with {len(self.waypoints)} goals.')

    def control_loop(self):
        if not self.waypoints or self.current_idx >= len(self.waypoints):
            self.stop()
            if not self.goal_completed:
                msg = Bool()
                msg.data = True
                self.goal_reached_pub.publish(msg)
                self.goal_completed = True
            return

        target_x, target_y = self.waypoints[self.current_idx]
        pose = self.get_current_robot_pose('map', 'baselink')
        if pose is None:
            pose = self.get_current_robot_pose('map', 'base_link')
        if pose is None:
            pose = self.get_current_robot_pose('map', 'base_link')
        if pose is None:
            pose = self.get_current_robot_pose('map', 'base_link')
        x, y, yaw_deg = pose    
        distance_to_goal = sqrt((target_x - x)**2 + (target_y - y)**2)
        desired_angle = atan2(target_y - y, target_x - x)
        desired_angle_deg = math.degrees(desired_angle)
        error_deg = (desired_angle_deg - yaw_deg + 180.0) % 360.0 - 180.0
        if distance_to_goal < 0.15:
            self.current_idx = self.current_idx + 1
        else:
            move_cmd = Twist()
            # TODO: Calculate the linear velocity based on the distance error
            heading_scale = max(0.0, math.cos(math.radians(error_deg)))
            move_cmd.linear.x = distance_to_goal * self.Kp_linear * heading_scale

            # TODO: Calculate the angular velocity based on the angle error
            move_cmd.angular.z = radians(error_deg) * self.Kp_angular

            # Limit the velocities for safety (max linear and angular speed)
            move_cmd.linear.x = max(0.0, min(move_cmd.linear.x, 0.3))  # Max linear speed: 0.3 m/s
            move_cmd.angular.z = max(-0.5, min(move_cmd.angular.z, 0.5))  # Max angular speed: 0.2rad/s

            # Publish the velocity command to move the robot
            self.vel_pub.publish(move_cmd)
            self.get_logger().info(f"linear velocity: {move_cmd.linear.x}")
            self.get_logger().info(f"angular velocity: {move_cmd.angular.z}") 


    def get_current_robot_pose(self, target_frame='map', source_frame='base_link'):
        try:
            t = self.tf_buffer.lookup_transform(
                target_frame,
                source_frame,
                rclpy.time.Time(),
                timeout=rclpy.duration.Duration(seconds=0.2)
            )

            x = t.transform.translation.x 
            y = t.transform.translation.y

            q = t.transform.rotation
            yaw_deg = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_euler('zyx',degrees=True)[0]
            return x, y, yaw_deg    
        except TransformException as ex:
            self.get_logger().warn(f'Could not get transform: {ex}')
            return None
    '''
    def stop(self):
        stop_cmd = Twist()
        stop_cmd.linear.x = 0.0
        stop_cmd.angular.z = 0.0
        self.vel_pub.publish(stop_cmd)
    
    def spin_for(self, sim_seconds, during=None, wall_timeout=None):
        """Spin until `sim_seconds` of simulation time have elapsed (robust to slow sims)."""
        wall_timeout = wall_timeout or sim_seconds * 20 + 30
        start_wall = time.time()
        while self.get_clock().now().nanoseconds == 0 and time.time() - start_wall < 30:
            rclpy.spin_once(self, timeout_sec=0.05)
        t0 = self.get_clock().now().nanoseconds
        while (self.get_clock().now().nanoseconds - t0) / 1e9 < sim_seconds:
            if during: during()
            rclpy.spin_once(self, timeout_sec=0.02)
            if time.time() - start_wall > wall_timeout:
                return False
        return True


def yaw_of(odom):
    q = odom.pose.pose.orientation
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def write_png(path, img):
    if img.encoding not in ("rgb8", "bgr8"):
        return False
    raw = bytes(img.data); w, h, step = img.width, img.height, img.step
    rows = b"".join(b"\x00" + raw[y * step:y * step + 3 * w] for y in range(h))
    def chunk(t, d): return struct.pack(">I", len(d)) + t + d + struct.pack(">I", zlib.crc32(t + d) & 0xffffffff)
    open(path, "wb").write(b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", w, h, 8, 2, 0, 0, 0))
                           + chunk(b"IDAT", zlib.compress(rows, 6)) + chunk(b"IEND", b""))
    return True


def main():
    save = sys.argv[sys.argv.index("--save-image") + 1] if "--save-image" in sys.argv else None
    rclpy.init(); n = Smoke(); results = []
    def check(name, ok, detail):
        results.append(ok); print(f"[{'PASS' if ok else 'FAIL'}] {name}: {detail}", flush=True)

    print("Waiting for data (5 s sim time)...", flush=True)
    n.spin_for(5.0)
    for t in ["/joint_states", "/odom", "/scan", "/front_range/scan", "/camera/image_raw", "/camera/camera_info"]:
        check(f"topic {t}", t in n.last, "receiving" if t in n.last else "NO DATA")
    if len(results) != sum(results):
        print("Missing topics - is the simulation running and the sensors system loaded?"); sys.exit(1)

    js = n.last["/joint_states"]
    check("joint names", EXPECTED_JOINTS <= set(js.name), ", ".join(js.name))

    s = n.last["/scan"]; valid = [r for r in s.ranges if s.range_min <= r <= s.range_max]
    rear = [r for i, r in enumerate(s.ranges) if abs(abs(s.angle_min + i * s.angle_increment) - math.pi) < math.radians(4)
            and s.range_min <= r <= s.range_max]
    check("LiDAR scan", s.header.frame_id == "laser_frame" and len(s.ranges) == 360 and len(valid) > 200,
          f"frame '{s.header.frame_id}', {len(s.ranges)} beams, {len(valid)} valid, "
          f"min {min(valid):.2f} m, max {max(valid):.2f} m")
    print(f"       rear sector (180 +/- 4 deg) hits: {len(rear)} at {[round(r, 3) for r in rear]} m "
          f"(camera mast shadow, expected ~0.21 m)")

    f = n.last["/front_range/scan"]
    fv = [r for r in f.ranges if f.range_min <= r <= f.range_max]
    
    fmin = min(fv) if fv else float("nan")
    
    check("Front range sensor", f.header.frame_id == "front_range_beam_frame" and len(fv) == len(f.ranges)
          and abs(fmin - 0.32) < 0.03,
          f"frame '{f.header.frame_id}', {len(f.ranges)} rays, min {fmin:.3f} m "
          f"(flat floor at 30 deg from 0.16 m height -> 0.320 m)")

    im, ci = n.last["/camera/image_raw"], n.last["/camera/camera_info"]
    check("Camera", im.width == 640 and im.height == 480 and im.header.frame_id == "camera_optical_frame"
          and ci.k[0] > 0, f"{im.width}x{im.height} {im.encoding}, frame '{im.header.frame_id}', fx {ci.k[0]:.1f}")
    if save:
        print(f"       saved camera frame: {save}" if write_png(save, im) else "       (could not save image)")

    # --- drive forward
    '''
    o0 = n.last["/odom"]
    x0, y0 = o0.pose.pose.position.x, o0.pose.pose.position.y

    tw = Twist()
    tw.linear.x = 0.3

    n.spin_for(3.0, during=lambda: n.cmd.publish(tw))
    js = n.last["/joint_states"]
    wv = {nm: v for nm, v in zip(js.name, js.velocity)}

    n.cmd.publish(Twist())
    n.spin_for(1.5, during=lambda: n.cmd.publish(Twist()))

    o1 = n.last["/odom"]
    d = math.hypot(o1.pose.pose.position.x - x0, o1.pose.pose.position.y - y0)

    wheel_w = [wv.get(j, 0) for j in sorted(EXPECTED_JOINTS - {"camera_pan_joint"})]
    check("Drive forward 0.3 m/s x 3 s", 0.6 < d < 1.0 and all(w > 2.0 for w in wheel_w),
          f"odom moved {d:.2f} m; wheel speeds {[round(w, 2) for w in wheel_w]} rad/s (expect ~4.0)")

    # --- rotate in place
    yaw0 = yaw_of(n.last["/odom"])
    p0 = n.last["/odom"].pose.pose.position
    
    tw = Twist()
    tw.angular.z = 1.0
    
    n.spin_for(3.0, during=lambda: n.cmd.publish(tw))
    js = n.last["/joint_states"]
    wv = {nm: v for nm, v in zip(js.name, js.velocity)}
    
    n.cmd.publish(Twist())
    n.spin_for(1.5, during=lambda: n.cmd.publish(Twist()))
    
    o2 = n.last["/odom"]
    dyaw = math.degrees((yaw_of(o2) - yaw0 + math.pi) % (2 * math.pi) - math.pi)
    
    drift = math.hypot(o2.pose.pose.position.x - p0.x, o2.pose.pose.position.y - p0.y)
    
    lr = (wv["front_left_wheel_joint"], wv["front_right_wheel_joint"])
    check("Rotate in place 1 rad/s x 3 s", lr[0] < -0.5 and lr[1] > 0.5 and abs(dyaw) > 60 and drift < 0.10,
          f"odom yaw change {dyaw:.0f} deg, position drift {drift*100:.1f} cm, "
          f"left/right wheel {lr[0]:.2f}/{lr[1]:.2f} rad/s (opposite signs)")
    
    # --- camera pan
    for target in (1.5708, -1.0, 0.0):
        n.spin_for(4.0, during=lambda: n.pan.publish(Float64(data=target)))
        js = n.last["/joint_states"]
        pos = dict(zip(js.name, js.position))["camera_pan_joint"]
        check(f"Camera pan to {target:+.2f} rad", abs(pos - target) < 0.05, f"reached {pos:+.3f} rad")
    '''
    tf_buffer = Buffer()
    
    o2 = n.last["/odom"]
    
    print(f"\n{sum(results)}/{len(results)} checks passed")
    print("engaging mapping mode")
    R = robot(1,0.0,0.0,yaw_of(o2),8.0,n,tf_buffer)
    while 1:
        R.map()
        cv.tag_lower("wall")
        cv.tag_lower("back")
        cv.update()
        if R.done: break
    while 1: cv.update()
    
    n.destroy_node(); rclpy.shutdown()
    sys.exit(0 if all(results) else 1)


if __name__ == "__main__":
    main()

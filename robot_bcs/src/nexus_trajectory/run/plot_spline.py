import os
import argparse
import numpy as np
import matplotlib.pyplot as plt
from mpl_toolkits import mplot3d
from scipy.integrate import simps
from scipy.optimize import curve_fit
from mpl_toolkits.mplot3d import Axes3D

def process(file):
    outfile = file.split('.')[0] + '.png'

    with open(file, "r") as f:
        lines = f.readlines()
    
    points = []
    for l in range(len(lines)):
        line = lines[l].split(" ")
        line = [i.strip('\n') for i in line]
        print (line)
        points.append([float(line[2]), float(line[3]), float(line[4])])
    
    x = [i[0] for i in points]
    y = [i[1] for i in points]
    z = [i[2] for i in points]
    fig = plt.figure()
    ax = fig.add_subplot(111, projection='3d')
    ax.scatter(x, y, z, marker='o')
    #ax.axis('equal')
    title = str(x[-1]) + ' ' + str(y[-1])    
    ax.set_title(title)
    ax.set_xlabel('X Label')
    ax.set_ylabel('Y Label')
    ax.set_zlabel('Z Label')
    ax.set_xlim(-0.4, 0.4)
    ax.set_ylim(-0.4, 0.4)
    
    plt.show()
    #plt.savefig(filename)

def main():
    parser = argparse.ArgumentParser("")
    parser.add_argument("-file", required=False, default="False")
    parser.add_argument("-folder", required=False, default="")
    
    args = parser.parse_args()
    file = args.file
    folder = args.folder

    if len(folder):
        files = [os.path.join(folder, i) for i in os.listdir(folder)]
        for file in files:
            process(file)
    else:
        if not len(file): raise Exception("no input file")
        process(file)
    
if __name__ == "__main__":
    main()

import os
import argparse
from pathlib import Path
from sklearn.linear_model import LinearRegression
import numpy as np
import matplotlib.pyplot as plt
import shutil
from mpl_toolkits import mplot3d
from scipy.integrate import simps
from scipy.optimize import curve_fit

def shorten_path(file_path, length):
    # Split the path into separate parts, select the last 
    # 'length' elements and join them again
    return Path(*Path(file_path).parts[:-length]).absolute()

def getAb(duration_file, i, plot_points=False):
    with open(duration_file, "r") as f:
        lines = f.readlines()
    
    distances = []
    durations = []
    for line in lines:
        
        line = line.split(" ")
        line = [i.strip('\n') for i in line]
        distances.append(float(line[0]))
        durations.append(float(line[1]))

    plt.figure(i)    
    
    if (plot_points):
        plt.scatter(distances, durations)

    reg = LinearRegression().fit(np.array(distances).reshape(-1, 1), np.array(durations).reshape(-1, 1))

    axes = plt.gca()
    x_vals = np.array(axes.get_xlim())
    y_vals = reg.intercept_[0] + reg.coef_[0][0] * x_vals
    plt.plot(x_vals, y_vals, '--')

    return (reg.coef_[0][0], reg.intercept_[0])

def objective(x, a, b, c):
	return a * np.exp(b * x) + c

def curveFit(duration_file, i, plot_points=False):
    with open(duration_file, "r") as f:
        lines = f.readlines()
    
    distances = []
    durations = []
    for line in lines:
        
        line = line.split(" ")
        line = [i.strip('\n') for i in line]
        distances.append(float(line[0]))
        durations.append(float(line[1]))
    
    plt.figure(i)    
    if plot_points:
        plt.scatter(distances, durations, alpha=0.5)

    popt, _ = curve_fit(objective, np.array(distances), np.array(durations))

    # summarize the parameter values
    a, b, c = popt
    
    axes = plt.gca()
    x_vals = np.array(axes.get_xlim())
    x_vals = np.linspace(0, x_vals[1], 50)
    y_vals = a * np.exp(b * x_vals) + c
    
    plt.plot(x_vals, y_vals, '--')
    return a, b, c
def main():
    parser = argparse.ArgumentParser("")
    parser.add_argument("-speed_folder", required=True)

    args = parser.parse_args()
    speed_folder = args.speed_folder

    file = os.path.abspath(__file__)
    parent_folder = str(shorten_path(file, 2))
    distance_folder = os.path.join(parent_folder, "distances", speed_folder)
    distance_files = [os.path.join(distance_folder, i) for i in os.listdir(distance_folder)]

    i = 0
    for distance_file in distance_files:
        assert os.path.exists(distance_file)
        #a, b = getAb(distance_file, i)
        #print (a, b)
        #print('y = %.5f * x + %.5f' % (a, b))
    
        a, b, c = curveFit(distance_file, i, plot_points=False)
        print (os.path.basename(distance_file))
        print('y = %.5f * e^(%.5f*x) + %.5f' % (a, b, c))
        i+=1

    plt.show()

if __name__ == "__main__":
    main()

import numpy as np
import matplotlib.pyplot as plt
from scipy.interpolate import griddata
import sys
import os
from scipy.optimize import curve_fit

# Define the model function; let's start with a simple second-order polynomial
# Define the model function for a fourth-order polynomial
def model_func(X, a, b, c, d, e, f, g, h, i, j, k, l, m, n, o):
    x, y = X
    return (a * x**4 + b * y**4 + c * x**3 * y + d * x**2 * y**2 + e * x * y**3 +
            f * x**3 + g * y**3 + h * x**2 * y + i * x * y**2 +
            j * x**2 + k * y**2 + l * x * y + m * x + n * y + o)

if len(sys.argv) != 2:
    print("Usage: python heatmap_script.py <file_path>")
    sys.exit(1)

# Get the file path from the command line argument
file_path = sys.argv[1]

# Check if the file exists
if not os.path.isfile(file_path):
    print(f"The file {file_path} does not exist.")
    sys.exit(1)

# Read the file
with open(file_path, 'r') as file:
    lines = file.readlines()

# Initialize variables to store data
delta_pose_x, delta_pose_y, delta_pose_z, target_x, target_y, expected_duration = [], [], [], [], [], []

# Parse the file
for line in lines:
    values = line.split()
    
    # Assuming each line has the format: 
    # delta_pose.x delta_pose.y delta_pose.z target_x target_y target_z expected_duration
    dx, dy, dz, tx, ty, tz, ed = map(float, values)
    
    # Add to the lists
    delta_pose_x.append(dx)
    delta_pose_y.append(dy)
    delta_pose_z.append(dz)
    target_x.append(tx)
    target_y.append(ty)
    expected_duration.append(ed)

# Check if all delta_pose values are the same
if all(x == delta_pose_x[0] for x in delta_pose_x) and \
   all(y == delta_pose_y[0] for y in delta_pose_y) and \
   all(z == delta_pose_z[0] for z in delta_pose_z):
    print(f"All delta_pose values are consistent: ({delta_pose_x[0]}, {delta_pose_y[0]})")
    central_delta_pose_x = delta_pose_x[0]
    central_delta_pose_y = delta_pose_y[0]
    
    # Define grid.
    xi = np.linspace(min(target_x), max(target_x), 100)
    yi = np.linspace(min(target_y), max(target_y), 100)
    xi, yi = np.meshgrid(xi, yi)

    # Interpolate using griddata
    zi = griddata((target_x, target_y), expected_duration, (xi, yi), method='cubic')

    # Create a heatmap
    heatmap, xedges, yedges = np.histogram2d(target_x, target_y, bins=(50, 50), weights=expected_duration)
    extent = [xedges[0], xedges[-1], yedges[0], yedges[-1]]
    
    # Plot the result as a continuous heatmap
    
    plt.figure()
    plt.imshow(zi, extent=(xi.min(), xi.max(), yi.min(), yi.max()), origin='lower', cmap='viridis', aspect='auto')
    plt.colorbar(label='Expected Duration')
    plt.scatter(central_delta_pose_x, central_delta_pose_y, c='red', s=100, label='Delta Pose (Central Point)')
    plt.legend()
    plt.title('Interpolated Heatmap of Expected Duration vs Target Position')
    plt.xlabel('Target X')
    plt.ylabel('Target Y')
    plt.xlim(-0.5, 0.5)  # Adjust the limits to center the plot at (0, 0)
    plt.ylim(-0.5, 0.5)
    # Save the plot to the same directory with the same basename
    basename = os.path.basename(file_path)
    dirname = os.path.dirname(file_path)
    plot_filename = os.path.splitext(basename)[0] + '_heatmap.png'
    plt.savefig(os.path.join(dirname, plot_filename))
    #plt.show()

    # Fit the model function to the data
    popt, pcov = curve_fit(model_func, (target_x, target_y), expected_duration)

    # Use the optimized parameters to predict the values for the grid
    zi = model_func((xi.flatten(), yi.flatten()), *popt).reshape(xi.shape)

    # Now plot the result as a continuous heatmap with the fitted function
    plt.figure()
    plt.imshow(zi, extent=(xi.min(), xi.max(), yi.min(), yi.max()), origin='lower', cmap='viridis', aspect='auto')
    plt.colorbar(label='Expected Duration')
    plt.scatter(central_delta_pose_x, central_delta_pose_y, c='red', s=100, label='Delta Pose (Central Point)')
    plt.legend()
    plt.title('Fitted Heatmap of Expected Duration vs Target Position')
    plt.xlabel('Target X')
    plt.ylabel('Target Y')
    plt.xlim(-0.5, 0.5)  # Adjust the limits to center the plot at (0, 0)
    plt.ylim(-0.5, 0.5)
    plt.show()

else:
    print("Error: Not all delta_pose values are consistent across the dataset.")
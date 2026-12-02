import numpy as np
import matplotlib.pyplot as plt

'''
header: 
  seq: 132
  stamp: 
    secs: 1697904609
    nsecs: 996655824
  frame_id: "left_overhead_color_optical_frame"
height: 384
width: 512
distortion_model: "plumb_bob"
D: [0.0, 0.0, 0.0, 0.0, 0.0]
K: [369.5686965447385, 0.0, 264.55951897762134, 0.0, 489.3765209641533, 199.99104301916122, 0.0, 0.0, 1.0]
R: [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
P: [368.84686279296875, 0.0, 264.0427845448976, 0.0, 0.0, 488.1020812988281, 199.47022318702602, 0.0, 0.0, 0.0, 1.0, 0.0]
binning_x: 0
binning_y: 0
roi: 
  x_offset: 0
  y_offset: 0
  height: 0
  width: 0
  do_rectify: False
'''

'''
- Translation: [0.576, 0.573, 0.776]
- Rotation: in Quaternion [0.702, 0.712, 0.001, -0.005]
            in RPY (radian) [-3.135, -0.008, 1.584]
            in RPY (degree) [-179.650, -0.455, 90.775]
'''


P = [368.84686279296875, 0.0, 264.0427845448976, 0.0, 0.0, 488.1020812988281, 199.47022318702602, 0.0, 0.0, 0.0, 1.0, 0.0]

qw, qx, qy, qz = 0.702, 0.712, 0.001, -0.005
# Rotation matrix from quaternion
R = np.array([
[1 - 2*qy**2 - 2*qz**2, 2*qx*qy - 2*qz*qw, 2*qx*qz + 2*qy*qw],
[2*qx*qy + 2*qz*qw, 1 - 2*qx**2 - 2*qz**2, 2*qy*qz - 2*qx*qw],
[2*qx*qz - 2*qy*qw, 2*qy*qz + 2*qx*qw, 1 - 2*qx**2 - 2*qy**2]
])

p = np.array([0.576, 0.573, 0.776])

# Define a function to calculate the magnitude of a matrix
def matrix_magnitude(matrix):
    return np.sqrt(np.sum(np.square(matrix)))


def jacobian_base_coordinate_with_respect_to_measurement(P0, P2, P5, P6, Z, a11, a12, a13, a21, a22, a23, a31, a32, a33, u, v):
    J = np.zeros((3, 3))

    t2 = 1.0 / P0
    t3 = 1.0 / P5
    t4 = P2 - u
    t5 = P6 - v

    J[0, 0] = Z * a11 * t2
    J[1, 0] = Z * a21 * t2
    J[2, 0] = Z * a31 * t2
    J[0, 1] = Z * a12 * t3
    J[1, 1] = Z * a22 * t3
    J[2, 1] = Z * a32 * t3
    J[0, 2] = (a13 - a11 * t2 * t4) - a12 * t3 * t5
    J[1, 2] = (a23 - a21 * t2 * t4) - a22 * t3 * t5
    J[2, 2] = (a33 - a31 * t2 * t4) - a32 * t3 * t5

    return J

def update_measurement_covariance(u, v, z, measurement_covariance):

    J = jacobian_base_coordinate_with_respect_to_measurement(
        P[0], P[2], 
        P[5], P[6],
        z,
        R[0][0], R[0][1], R[0][2],
        R[1][0], R[1][1], R[1][2],
        R[2][0], R[2][1], R[2][2],
        u, v
    )

    C = J @ measurement_covariance @ J.T

    return C.flatten().tolist()


def main(u_v_std_dev, depth_std_dev):

    # Define the image dimensions
    width = 512
    height = 384
    z = 0.6

    # Initializing an array to store the covariance matrices for each pixel
    covariance_matrices = np.empty((height, width), dtype=object)
    
    for u in range(width):
        for v in range(height):
            
            # Creating the measurement_covariance 3x3 diagonal matrix
            measurement_covariance = np.diag([u_v_std_dev**2, u_v_std_dev**2, depth_std_dev**2])
            
            # Calling update_measurement_covariance function
            covariance_matrix = update_measurement_covariance(u, v, z, measurement_covariance)
            
            # Storing the covariance matrix at the respective pixel position
            covariance_matrices[v, u] = np.array(covariance_matrix).reshape(3, 3)


    # Initialize an array to store the magnitudes
    magnitude_array = np.zeros((height, width))

    # Calculate the magnitudes
    for u in range(width):
        for v in range(height):
            mag = matrix_magnitude(covariance_matrices[v, u])
            magnitude_array[v, u] = mag

    # Visualize the magnitudes
    plt.imshow(magnitude_array, cmap='Spectral')
    plt.colorbar()
    plt.title('Covariance Matrix Magnitudes')
    plt.xlabel('u (Pixel Position)')
    plt.ylabel('v (Pixel Position)')

    # save the figure to a file
    filename = f"covariance_{u_v_std_dev}_{depth_std_dev}.png"
    plt.savefig(filename, dpi=300, bbox_inches='tight')  # Save the figure with a specific dpi and tight bounding box

    plt.show()


default_covariance = np.zeros((3, 3))
default_covariance[0][0] = 0.005
default_covariance[1][1] = 0.005
default_covariance[2][2] = 0.005

default_magnitude = matrix_magnitude(default_covariance)
print ("default magninute with diagonal values at 0.005: ", default_magnitude)

# Define your values for u_v_std_dev and depth_std_dev here
u_v_std_dev = 10  # example value, you can change this
depth_std_dev = 0.1  # example value, you can change this

main(u_v_std_dev, depth_std_dev)

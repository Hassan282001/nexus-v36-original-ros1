import argparse
import os
import numpy as np

def get_diffs(f):
    with open(f, 'r') as file:
        lines = file.readlines()
    for i in range(len(lines)):
        l = lines[i].strip('\n')
        lines[i] = float(l)
    return lines

def main():
    parser = argparse.ArgumentParser("")
    parser.add_argument("-f", required=True)
    args = parser.parse_args()
    folder = args.f
    files = [os.path.join(folder, i) for i in os.listdir(folder) if "txt" in i]
    diff_vec = []
    for f in files:
        diffs = get_diffs(f)
        diff_vec.append(diffs)

    diff_vec = np.array(diff_vec)

    for i in range(diff_vec.shape[1]):
        v = np.var(diff_vec[:, i], axis=-1)
        print (diff_vec[:, i], v)

if __name__ == '__main__':
    main()
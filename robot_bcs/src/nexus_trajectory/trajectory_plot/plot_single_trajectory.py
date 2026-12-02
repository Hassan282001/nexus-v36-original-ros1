def main():
    filename = "/home/jad/Desktop/trajectory/Sshape.txt"
    coords = []
    with open(filename, "r") as f:
        lines = f.readlines()
        for line in lines:
            line.strip("\n")
            line = line.split(" ")
            for i in range(len(line)):
                if line[i] == "C_Pos:":
                    coord = line[i+1:i+4]
                    coords.append(coord)
    
    x = [float(i[0]) for i in coords]
    y = [float(i[1]) for i in coords]
    z = [float(i[2]) for i in coords]
    print (x, y ,z)

    import matplotlib.pyplot as plt
    from mpl_toolkits.mplot3d import Axes3D
    fig = plt.figure(figsize=(4,4))
    ax = fig.add_subplot(111, projection='3d')
    ax.plot(x,y,z)
    plt.show()

if __name__ == "__main__":
    main()
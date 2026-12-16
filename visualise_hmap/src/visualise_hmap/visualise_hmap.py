import re
import numpy as np
import matplotlib
matplotlib.use("Agg")  # non-interactive backend, faster and safe for multiprocessing
import matplotlib.pyplot as plt
from multiprocessing import Pool
from pathlib import Path
import pandas as pd
import imageio.v2 as imageio
import os

cnt = 0

class HeightMap:
    def __init__(self, lower_bounds, upper_bounds, cells):
        self.lower_bounds = lower_bounds
        self.upper_bounds = upper_bounds
        self.cells = cells

    def save(self, title, vmin = None, vmax = None):
        """Save the heightmap as an image using imshow."""
        fig, ax = plt.subplots()
        if vmin and vmax:
            im = ax.imshow(self.cells.T, cmap="plasma", vmin = vmin, vmax = vmax)  # transpose so it's the right way round
        else:
             im = ax.imshow(self.cells.T, cmap="plasma")
        cbar = fig.colorbar(im)
        cbar.set_label("Depth (m)", size=16)
        cbar.ax.tick_params(labelsize=16)
        ax.set_xticks([])
        ax.set_yticks([])
        fig.savefig(f"{title}.png", dpi=200)
        plt.close(fig)

    def save_surface(self, title):
        """Save the heightmap as a 3D surface."""
        h, w = self.cells.shape
        x, y = np.meshgrid(np.arange(h), np.arange(w), indexing="ij")
        fig = plt.figure()
        ax = fig.add_subplot(projection="3d")

        lo, hi = np.nanmin(self.cells), np.nanmax(self.cells)
        ax.plot_surface(x, y, self.cells, vmin=lo - (hi - lo), vmax=hi,
                        cmap="terrain", rstride=4, cstride=4) # subsample for speed
        
        ax.set_xticks([])
        ax.set_yticks([])
        fig.savefig(f"{title}.png", dpi=200) 

        plt.close(fig)


_num_re = re.compile(r"[^0-9\.,]")


def heightmap_from_file(path):
    """Load a heightmap from a text file.."""
    with open(path) as f:
        try:
            header = f.readline()
            split = header.split("[")
            low = [float(v) for v in _num_re.sub("", split[1]).split(",") if v]
            high = [float(v) for v in _num_re.sub("", split[2]).split(",") if v]
        except:
            #print("no header")
            low = [0, 0]
            high = [0, 0]

        # Parse the rest in C instead of looping in Python
        cells = pd.read_csv(f, header=None).dropna(axis=1, how="all").to_numpy(dtype=np.float64)

    # Original code treated "0.0" as missing
    #cells[cells == 0.0] = np.nan
    return HeightMap(low[:2], high[:2], cells)


def get_group_final(base, testname):

    hmaps = []

    #Go through every directory
    for folder in os.listdir(base):
        #Only look at tests with the same name
        if testname in folder and "control" not in folder and "8" not in folder:
            filepath = base + folder
            
            hmap_files = []

            #Get all the heightmap texts
            for file in os.listdir(filepath):
                if "hmap" in file and ".txt" in file:
                    hmap_files.append(filepath + "/" + file)
                    
            #Reverse sort by numerical order
            hmap_files.sort(key=lambda var:[int(x) if x.isdigit() else x for x in re.findall(r'[^0-9]|[0-9]+', var)])
            #Put the last in the heightmaps list
            hmaps.append(hmap_files[-1])

    hmaps = [heightmap_from_file(fp) for fp in hmaps]

    return hmaps




#Process one particular heightmap
def process(no, base="../../../Data/test_dumps/hline-10"):

    #Account for no float on text
    if no == 0.0:
        no = "0"

    try:    

            hmap = heightmap_from_file(f"{base}/hmap_{no}.txt")
            hmap.save(f"{base}/hmap_{no}", 0.3, 0.5)
        

            try: 
                """
                scp trl@192.168.55.1:~/Documents/Programming/trl_cam_subsystem/out/varmap_* ./
                """

                var = heightmap_from_file(f"{base}/varmap_{no}.txt")
                var.save(f"{base}/varmap_{no}")
            except:
                print("Failed to create variance map")

    except:
        print(f"{no} doesnt exist!")


#Animate a set of heightmaps - requires them to have been generated first
def animate(base = "../../../Data/test_dumps/hline-10", op = ".gif"):

    #Save the heightmap gifs
    with imageio.get_writer(f"{base}/hmap{op}", mode="I", fps = 10, loop=0) as writer: 

        for dirpath, dirs, filenames in os.walk(base):

            filenames.sort(key=lambda var:[int(x) if x.isdigit() else x for x in re.findall(r'[^0-9]|[0-9]+', var)])

            for file in filenames:
                if ".png" in file and "hmap" in file:
                    image = imageio.imread(os.path.abspath(os.path.join(dirpath, file)))
                    writer.append_data(image)


    #Save the variance gifs
    try:
        with imageio.get_writer(f"{base}/varmap{op}", mode="I", fps = 10, loop=0) as writer: 

            for dirpath, dirs, filenames in os.walk(base):

                filenames.sort(key=lambda var:[int(x) if x.isdigit() else x for x in re.findall(r'[^0-9]|[0-9]+', var)])

                for file in filenames:
                    if ".png" in file and "varmap" in file:
                        image = imageio.imread(os.path.abspath(os.path.join(dirpath, file)))
                        writer.append_data(image)
    except:
        print("Failed to animate variance maps")



    return

#Take a group of tests all with the same name format and plot the matching final heightmaps
def group_plot_final(base = "../../../Data/test_dumps/",testname = "hline", op=".png"):

    hmaps = get_group_final(base, testname)

    #Calculate the width and height for the subplot
    width, height = close_factors(len(hmaps))
    hmap_total = 0
    
    fig, ax = plt.subplots(height, width, figsize=(10,10))

    for i in range(height):
        for j in range(width):
            curr_map = hmaps[hmap_total]
            hmap_total += 1
            im = ax[i][j].imshow(curr_map.cells.T, cmap = "plasma")
            ax[i][j].set_xticks([])
            ax[i][j].set_yticks([])

    plt.subplots_adjust(
    left=0.03,
    right=0.98,
    wspace=0.08,
    hspace=0.1
    )
    
    #cbar_ax = fig.add_axes([0.85, 0.15, 0.05, 0.7])
    cbar = fig.colorbar(im, orientation="horizontal", location="bottom", ax=ax.ravel().tolist())
    cbar.ax.tick_params(labelsize=16)    
    cbar.set_label("Depth (m)", size=16)
    
    fig.suptitle("Horizontal line variation", fontsize = 20, x=0.5, y=0.8)
    #fig.tight_layout()
    fig.savefig(f"final.png", dpi=200, bbox_inches="tight")
    plt.close(fig)
    
    return


#Plot the mean value of a group of heightmaps
def group_plot_mean(base = "../../../Data/test_dumps/",testname = "hline", op=".png"):

    hmaps = get_group_final(base, testname)

    #Extract the cells
    cell_array = [hmap.cells.T for hmap in hmaps]

    #Pad every array to be the maximum size
    shapes =[array.shape for array in cell_array]
    m,n = max([shape[0] for shape in shapes]), max([shape[1] for shape in shapes])

    shaped_array = []

    for (i, array) in enumerate(cell_array):
        new_array = np.zeros((m,n), array.dtype)
        new_array[:shapes[i][0], :shapes[i][1]] = array
        shaped_array.append(new_array)

    avg_map_cells = np.nanmean(np.array(shaped_array), axis=0)

    fig, ax = plt.subplots()
    im = ax.imshow(avg_map_cells, cmap="plasma", vmin=0.2, vmax=0.4)
    cbar = fig.colorbar(im)
    cbar.set_label("Depth (m)", size=16)
    cbar.ax.tick_params(labelsize=16)
    ax.set_xticks([])
    ax.set_yticks([])
    fig.savefig(f"avg.png", dpi=200)
    plt.close(fig)

#Plot the variance of a group of heightmaps
def group_plot_var(base = "../../../Data/test_dumps/",testname = "hline", op=".png"):

    hmaps = get_group_final(base, testname)

    #Extract the cells
    cell_array = [hmap.cells.T for hmap in hmaps]

    #Pad every array to be the maximum size
    shapes =[array.shape for array in cell_array]
    m,n = max([shape[0] for shape in shapes]), max([shape[1] for shape in shapes])

    shaped_array = []

    for (i, array) in enumerate(cell_array):
        new_array = np.full((m,n), np.nan, array.dtype)
        new_array[:shapes[i][0], :shapes[i][1]] = array
        shaped_array.append(new_array)

    avg_map_cells = np.nanvar(np.array(shaped_array), axis=0)

    fig, ax = plt.subplots()
    im = ax.imshow(avg_map_cells, cmap="plasma", vmin=0.0, vmax=0.0002)
    cbar = fig.colorbar(im)
    cbar.set_label("Variance", size=16)
    cbar.ax.tick_params(labelsize=16)
    ax.set_xticks([])
    ax.set_yticks([])
    fig.savefig(f"var.png", dpi=200)
    plt.close(fig)





# Source - https://stackoverflow.com/a/77243426
# Posted by C L
# Retrieved 2026-12-15, License - CC BY-SA 4.0
def close_factors(number):
    ''' 
    find the closest pair of factors for a given number - useful for pyplot spacing
    '''
    factor1 = 0
    factor2 = number
    while factor1 +1 <= factor2:
        factor1 += 1
        if number % factor1 == 0:
            factor2 = number // factor1
        
    return factor1, factor2




if __name__ == "__main__":

    #with Pool() as pool:
    #    pool.map(process, range(0,73), chunksize=8)


    #animate()

    group_plot_mean()
    group_plot_var()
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

    def save(self, title, vmin, vmax):
        """Save the heightmap as an image using imshow."""
        fig, ax = plt.subplots()
        im = ax.imshow(self.cells.T, cmap="plasma", vmin = vmin, vmax = vmax)  # transpose so it's the right way round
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

#Process one particular heightmap
def process(no, base="../../../Data/test_dumps/async_circle_var"):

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
                var.save(f"{base}/varmap_{no}", 0.0, 0.00002)
            except:
                print("Failed to create variance map")

    except:
        print(f"{no} doesnt exist!")


#Animate a set of heightmaps - requires them to have been generated first
def animate(base = "../../../Data/test_dumps/async_circle_var", op = ".gif"):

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


if __name__ == "__main__":

    with Pool() as pool:
        pool.map(process, range(0,116), chunksize=8)


    animate()
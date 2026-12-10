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

    def save(self, title):
        """Save the heightmap as an image using imshow."""
        fig, ax = plt.subplots()
        im = ax.imshow(self.cells.T, cmap="plasma")#, vmin = 0.0, vmax = 0.8)  # transpose so it's the right way round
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
        ax.plot_surface(x, y, self.cells, vmin=np.nanmin(self.cells) * 2,
                        cmap="terrain", rstride=4, cstride=4)  # subsample for speed
        ax.set_xticks([])
        ax.set_yticks([])
        fig.savefig(f"{title}.png", dpi=200) 
        plt.close(fig)


_num_re = re.compile(r"[^0-9\.,]")


def heightmap_from_file(path):
    """Load a heightmap from a text file.."""
    with open(path) as f:
        header = f.readline()
        split = header.split("[")
        low = [float(v) for v in _num_re.sub("", split[1]).split(",") if v]
        high = [float(v) for v in _num_re.sub("", split[2]).split(",") if v]

        # Parse the rest in C instead of looping in Python
        cells = pd.read_csv(f, header=None).dropna(axis=1, how="all").to_numpy(dtype=np.float64)

    # Original code treated "0.0" as missing
    #cells[cells == 0.0] = np.nan
    return HeightMap(low[:2], high[:2], cells)

#Process one particular heightmap
def process(no, base="../../../Data/test_dumps/fidelity-sweep-random-traj"):

    #Account for no float on text
    if no == 0.0:
        no = "0"

    try:    

        for i in range(0, 11):

            hmap = heightmap_from_file(f"{base}/setting_{i}_traj_{no}_hmap.txt")
            hmap.save(f"{base}/setting_{i}_traj_{no}")
    except:
        print(f"{no} doesnt exist!")


#Animate a set of heightmaps - requires them to have been generated first
def animate(min, max, base = "../../../Data/test_dumps/fidelity-sweep-random-traj", op = "output.gif"):


    with imageio.get_writer(f"{base}/{op}", mode="I", fps = 10, loop=0) as writer: 


        for dirpath, dirs, filenames in os.walk(base):

            filenames.sort(key=lambda var:[int(x) if x.isdigit() else x for x in re.findall(r'[^0-9]|[0-9]+', var)])

            for file in filenames:
                if ".png" in file:
                    image = imageio.imread(os.path.abspath(os.path.join(dirpath, file)))
                    writer.append_data(image)





    return


if __name__ == "__main__":

    with Pool() as pool:
        pool.map(process, range(0,10), chunksize=8)

    animate(0, 186)


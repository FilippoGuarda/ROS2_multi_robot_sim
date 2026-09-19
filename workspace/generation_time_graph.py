"""Analytical generation-time comparison heatmap.

This script is independent of the CSV-log statistics. It compares the
analytical metric-graph cost against the topological/BFS-MAS cost as a function
of map size and fleet size.

Output:
    output/t_diff_heatmap.png
"""
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.colors as mcolors
import matplotlib.pyplot as plt
import numpy as np

plt.rcParams.update({
    "font.size": 14,
    "axes.titlesize": 16,
    "axes.labelsize": 14,
    "xtick.labelsize": 12,
    "ytick.labelsize": 12,
    "legend.fontsize": 12,
    "figure.titlesize": 18,
})

OUT_DIR = Path("output")
OUT_DIR.mkdir(exist_ok=True)


def astar_time(map_size_pixels):
    """Analytical A* cost approximation from the original script, in seconds."""
    return 0.03 * map_size_pixels / 10000.0


def metric_map_time(map_size_pixels, fleet_size):
    """Cost-matrix generation time on the metric graph, in seconds."""
    return (fleet_size ** 2) * astar_time(map_size_pixels)


def bfs_mas_time(map_size_pixels, fleet_size):
    """Topological/BFS-MAS time including graph-generation time, in seconds."""
    graph_generation_time = (2.3e-5) * map_size_pixels + 0.026
    compression_factor = 97.0
    return (fleet_size ** 2) * astar_time(map_size_pixels) / compression_factor + graph_generation_time


def main(
    x_range=(1, 10000),
    nx=800,
    fleet_min=1,
    fleet_max=10,
    fleet_step=1,
    cmap="plasma",
    out_path=OUT_DIR / "t_diff_heatmap.png",
):
    map_sizes = np.linspace(*x_range, nx)
    fleet_sizes = np.arange(fleet_min, fleet_max + 1, fleet_step)
    X, Y = np.meshgrid(map_sizes, fleet_sizes)

    z_metric = metric_map_time(X, Y)
    z_bfs = bfs_mas_time(X, Y)
    z_diff = z_metric - z_bfs

    zmin, zmax = float(z_diff.min()), float(z_diff.max())
    norm = mcolors.Normalize(vmin=zmin, vmax=zmax)

    fig, ax = plt.subplots(figsize=(11, 6))
    mesh = ax.pcolormesh(
        map_sizes,
        fleet_sizes,
        z_diff,
        cmap=cmap,
        norm=norm,
        shading="nearest",
    )

    if zmin <= 0.0 <= zmax:
        boundary = ax.contour(X, Y, z_diff, levels=[0], colors="red", linewidths=2.2)
        ax.clabel(boundary, fmt="Metric = BFS-MAS", fontsize=9)

    cbar = fig.colorbar(mesh, ax=ax, pad=0.02)
    cbar.set_label("Path-finding time difference [s]")
    cbar.set_ticks(np.linspace(zmin, zmax, 8))

    ax.set_yticks(fleet_sizes)
    ax.set_xlabel("Map size [pixels]")
    ax.set_ylabel("Robot fleet size")
    ax.set_title(
        "Analytical cost-matrix generation-time difference\n"
        "metric graph minus topological/BFS-MAS graph"
    )
    ax.grid(False)
    fig.tight_layout()
    fig.savefig(out_path, dpi=200, bbox_inches="tight")
    plt.close(fig)
    print(f"saved {out_path}")
    return X, Y, z_diff


if __name__ == "__main__":
    main()

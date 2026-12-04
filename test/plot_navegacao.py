import yaml
import numpy as np
import matplotlib.pyplot as plt
from PIL import Image
import os
from matplotlib.collections import LineCollection
from matplotlib.transforms import Affine2D
from matplotlib.ticker import MultipleLocator


def plot_mapa(ax, trans, yaml_file):
    # Lê o arquivo YAML
    with open(yaml_file, 'r') as f:
        metadata = yaml.safe_load(f)

    # Caminho para o PGM
    pgm_file = os.path.join(os.path.dirname(yaml_file), metadata['image'])

    # Lê a imagem
    mapa = np.flipud(np.array(Image.open(pgm_file)))

    # Informações do mapa
    resolution = metadata['resolution']
    origin = metadata['origin']

    height, width = mapa.shape

    extent = [
        origin[0],
        origin[0] + width * resolution,
        origin[1],
        origin[1] + height * resolution
    ]
    ax.set_xlim(extent[0], extent[1])
    ax.set_ylim(extent[2], extent[3])
    ax.imshow(
        mapa,
        cmap='gray',
        origin='lower',
        extent=extent,
        vmin=0,
        vmax=255,
        transform=trans
    )


def plot_trajetoria(ax, trans,traj_file):
    traj = np.loadtxt(
        traj_file,
        delimiter=','
    )

    x = traj[:, 0]
    y = traj[:, 1]

    # Cria os segmentos da linha
    points = np.array([x, y]).T.reshape(-1, 1, 2)
    segments = np.concatenate([points[:-1], points[1:]], axis=1)

    # Colore cada segmento conforme sua posição na trajetória
    lc = LineCollection(
        segments,
        cmap='plasma',      # experimente também: plasma, turbo, inferno
        linewidth=2,
        transform=trans
    )
    lc.set_array(np.arange(len(segments)))

    ax.add_collection(lc)

    # Início e fim
    ax.scatter(x[0], y[0], c='lime', s=80, marker='o', label='Início', zorder=3,transform=trans)
    ax.scatter(x[-1], y[-1], c='red', s=80, marker='x', label='Fim', zorder=3,transform=trans)

    # Barra de cores
    cbar = plt.colorbar(lc, ax=ax)
    cbar.set_ticks([])          # Remove a numeração
    cbar.set_label("Trajetoria do Robô", rotation=270, labelpad=15)

# Cria apenas uma figura
fig, ax = plt.subplots(figsize=(8, 6),
                        constrained_layout=True)
trans = Affine2D().rotate_deg_around(0, 0, 90) + ax.transData

# Paths relative to this script's folder, so it runs from any directory
SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
plot_mapa(ax,trans,os.path.join(SCRIPT_DIR, 'results/office/mapa.yaml'))
plot_trajetoria(ax,trans,os.path.join(SCRIPT_DIR, 'results/office/Laplace.txt'))
ax.set_title('Mapa e Trajetória do Robô')
ax.set_xlabel('x (m)')
ax.set_ylabel('y (m)')
ax.grid(True, which='major', linestyle='--', linewidth=0.5)
ax.axis('equal')
ax.xaxis.set_major_locator(MultipleLocator(5))
ax.yaxis.set_major_locator(MultipleLocator(5))

ax.legend(draggable=True)

plt.show()
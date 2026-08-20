import os

import matplotlib.pyplot as plt
import numpy as np
import yaml
from PIL import Image
from matplotlib.transforms import Affine2D


# Pasta que contem as subpastas dos resultados.
PASTA_BASE = os.path.join(os.path.dirname(__file__), "results", "tests2")
ARQUIVO_EPS = os.path.join(os.path.dirname(__file__), "mosaico.eps")

# As pastas sao fixas pelo nome do metodo. Edite apenas os numeros dos mapas.

METODOS = ["Laplace", "HSP", "Orientado", "Proposto"]

PASTAS = [
    "Laplace_office",
    "HSP_office",
    "oriented_office",
    "best_office",
]

MAPAS_LAPLACE = [1, 2, 3, 4, 5, 6, 7, 8, 9, 10]
MAPAS_HSP = [1, 2, 3, 4, 5, 7, 8, 9, 11, 13]
MAPAS_ORIENTED = [3, 5, 6, 7, 8, 11, 12, 13, 16, 17]
MAPAS_BEST = [2, 4, 5, 6, 7, 8, 11, 12, 13, 14]


"""PASTAS = [
    "Laplace_office2",
    "HSP_office2",
    "oriented_office2",
    "best_office2",
]

MAPAS_LAPLACE = [1, 2, 3, 4, 5, 6, 7, 8, 9, 10]
MAPAS_HSP = [1, 2, 3, 4, 5, 6, 7, 8, 9, 10]
MAPAS_ORIENTED = [1, 2, 3, 4, 5, 6, 7, 8, 9, 10]
MAPAS_BEST = [1, 2, 3, 4, 5, 6, 7, 8, 9, 10]"""


"""PASTAS = [
    "Laplace_office3",
    "HSP_office3",
    "oriented_office3",
    "best_office3",
]

MAPAS_LAPLACE = [1, 2, 3, 4, 5, 6, 7, 8, 9, 10]
MAPAS_HSP = [1, 2, 3, 4, 5, 6, 7, 8, 9, 10]
MAPAS_ORIENTED = [1, 2, 3, 4, 5, 6, 7, 8, 9, 10]
MAPAS_BEST = [1, 2, 3, 4, 5, 6, 7, 8, 9, 10]"""

"""PASTAS = [
    "Laplace_pillar",
    "HSP_pillar",
    "oriented_pillar",
    "best_pillar",
]

MAPAS_LAPLACE = [1, 2, 3, 4, 5, 6, 7, 8, 9, 10]
MAPAS_HSP = [1, 2, 3, 4, 5, 6, 7, 8, 9, 10]
MAPAS_ORIENTED = [2, 4, 5, 6, 7, 8, 9, 11, 12, 13]
MAPAS_BEST = [1, 2, 3, 4, 5, 6, 7, 8, 9, 10]"""


"""PASTAS = [
    "Laplace_willow",
    "HSP_willow",
    "oriented_willow",
    "best_willow",
]

MAPAS_LAPLACE = [3, 8, 9, 10, 11, 14, 16, 20, 22, 23]
MAPAS_HSP = [2, 5, 6, 9, 10, 11, 14, 15, 16, 17]
MAPAS_ORIENTED = [1, 3, 6, 8, 9, 15, 16, 17, 23, 24]
MAPAS_BEST = [1, 4, 6, 10, 12, 17, 18, 23, 24, 28]"""

MAPAS = [
    MAPAS_LAPLACE,
    MAPAS_HSP,
    MAPAS_ORIENTED,
    MAPAS_BEST,
]
NUM_COLUNAS = 10


def plot_mapa(ax, yaml_file):
    with open(yaml_file, "r") as arquivo:
        metadata = yaml.safe_load(arquivo)

    imagem = os.path.join(os.path.dirname(yaml_file), metadata["image"])
    mapa = np.flipud(np.array(Image.open(imagem)))

    resolution = metadata["resolution"]
    origin = metadata["origin"]
    height, width = mapa.shape
    extent = [
        origin[0],
        origin[0] + width * resolution,
        origin[1],
        origin[1] + height * resolution,
    ]

    transform = Affine2D() + ax.transData
    ax.imshow(
        mapa,
        cmap="gray",
        origin="lower",
        extent=extent,
        vmin=0,
        vmax=255,
        transform=transform,
    )


def main():
    if len(PASTAS) != 4:
        raise ValueError("PASTAS deve conter exatamente quatro pastas.")
    nomes_listas = [
        "MAPAS_LAPLACE",
        "MAPAS_HSP",
        "MAPAS_ORIENTED",
        "MAPAS_BEST",
    ]
    if len(MAPAS) != 4:
        raise ValueError("MAPAS deve conter as quatro listas dos metodos.")
    for nome, numeros in zip(nomes_listas, MAPAS):
        if len(numeros) != NUM_COLUNAS:
            raise ValueError(
                f"{nome} tem {len(numeros)} valores; informe exatamente 10 numeros."
            )

    fig, axes = plt.subplots(
        nrows=4,
        ncols=NUM_COLUNAS,
        figsize=(18, 9),
        constrained_layout=True,
        squeeze=False,
    )

    for linha, (pasta, numeros) in enumerate(zip(PASTAS, MAPAS)):
        for coluna, numero in enumerate(numeros):
            ax = axes[linha, coluna]
            yaml_file = os.path.join(
                PASTA_BASE,
                pasta,
                f"mapa_exp{numero}.yaml",
            )

            if os.path.isfile(yaml_file):
                plot_mapa(ax, yaml_file)
                ax.axis("equal")
                ax.grid(True, linestyle="--", linewidth=0.3)
            else:
                ax.text(
                    0.5,
                    0.5,
                    "Mapa nao encontrado",
                    ha="center",
                    va="center",
                    transform=ax.transAxes,
                )

            ax.set_xticks([])
            ax.set_yticks([])

        axes[linha, 0].set_ylabel(METODOS[linha], fontsize=10)

    #fig.suptitle("Mosaico de mapas", fontsize=14)
    fig.savefig(ARQUIVO_EPS, format="eps", bbox_inches="tight")
    plt.show()


if __name__ == "__main__":
    main()

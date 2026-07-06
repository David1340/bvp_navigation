import numpy as np
import matplotlib.pyplot as plt

def plot_potential():
    # Lê a matriz
    U = np.loadtxt("C:/desenvolvimento/BVP/potencial.csv", delimiter=",")

    # Cria grid de coordenadas
    j = np.arange(U.shape[0])
    i = np.arange(U.shape[1])
    I, J = np.meshgrid(i, j)

    # Plot 3D
    fig = plt.figure()
    ax = fig.add_subplot(111, projection="3d")
    ax.plot_surface(I, J, U, cmap="viridis")
    ax.set_xlabel("i")
    ax.set_ylabel("j")
    ax.set_zlabel("U")
    plt.show()

def plot_potential_field():
    # Lê a matriz
    U = np.loadtxt("C:/desenvolvimento/BVP/potencial.csv", delimiter=",")

    # Cria grid de coordenadas
    j = np.arange(U.shape[0])
    i = np.arange(U.shape[1])
    I, J = np.meshgrid(i, j)

    # Calcula o gradiente
    dU_dj, dU_di = np.gradient(U)
    norm =  np.hypot(dU_dj, dU_di)
    dU_dj = -dU_dj / norm
    dU_di = -dU_di / norm
    # Plot do campo vetorial
    fig, ax = plt.subplots()
    
    ax.quiver(I, J, dU_di, dU_dj,
            angles='xy', scale_units='xy', scale=1,
            color='b', width=0.002)
    ax.set_aspect('equal')  # MATLAB mantém proporção dos eixos
    ax.set_xlabel('i')
    ax.set_ylabel('j')
    plt.show()

#plot_potential()
plot_potential_field()
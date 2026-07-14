import numpy as np
import matplotlib.pyplot as plt


def bilinear_gradient(U, px, py):
    U = np.asarray(U, dtype=float)
    x1 = int(np.floor(px))
    y1 = int(np.floor(py))
    x2 = x1 + 1
    y2 = y1 + 1

    height, width = U.shape
    if x1 < 1 or x2 >= width - 1 or y1 < 1 or y2 >= height - 1:
        return np.array([0.0, 0.0], dtype=float)

    a1 = x2 - px
    a2 = px - x1
    b1 = y2 - py
    b2 = py - y1

    def gradient_at(y, x):
        gx = -(U[y, x + 1] - U[y, x - 1]) * 0.5
        gy = -(U[y + 1, x] - U[y - 1, x]) * 0.5
        norm = np.hypot(gx, gy)

        gx /= norm
        gy /= norm

        if not np.isfinite(gx) or not np.isfinite(gy):
            return np.array([0.0, 0.0], dtype=float)

        return np.array([gx, gy], dtype=float)

    g11 = gradient_at(y1, x1)
    g21 = gradient_at(y1, x2)
    g12 = gradient_at(y2, x1)
    g22 = gradient_at(y2, x2)

    gx = (
        a1 * b1 * g11[0]
        + a2 * b1 * g21[0]
        + a1 * b2 * g12[0]
        + a2 * b2 * g22[0]
    )
    gy = (
        a1 * b1 * g11[1]
        + a2 * b1 * g21[1]
        + a1 * b2 * g12[1]
        + a2 * b2 * g22[1]
    )

    return np.array([gx, gy], dtype=float)


def calculate_path(start, goal, U, step_size=1.0, max_steps=1000):
    path = [np.asarray(start, dtype=float)]
    current_position = np.asarray(start, dtype=float).copy()

    for _ in range(max_steps):
        if current_position[0] < 0 or current_position[0] >= U.shape[1] or current_position[1] < 0 or current_position[1] >= U.shape[0]:
            break  # Sai do grid

        gradient = bilinear_gradient(U, current_position[0], current_position[1])
        if np.linalg.norm(goal - current_position) <= 2e-2:
            break  # Chegou a um ponto crítico

        current_position = current_position + step_size * gradient
        path.append(current_position.copy())

    return np.array(path, dtype=float)

def plot_potential():
    # Lê a matriz
    U = np.loadtxt("src/bvp_navigation/test/potencial.csv", delimiter=",")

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
    U = np.loadtxt("src/bvp_navigation/test/potencial.csv", delimiter=",")

    # Cria grid de coordenadas
    j = np.arange(U.shape[0])
    i = np.arange(U.shape[1])
    I, J = np.meshgrid(i, j)

    # Calcula o gradiente
    dU_dj, dU_di = np.gradient(U)
    norm = np.hypot(dU_dj, dU_di)
    #safe_norm = np.where(norm > 1e-12, norm, 1.0)
    dU_dj = -dU_dj / norm
    dU_di = -dU_di / norm
    # Plot do campo vetorial
    fig, ax = plt.subplots()
    step = 2
    ax.quiver(I[::step, ::step], J[::step, ::step], dU_di[::step, ::step], dU_dj[::step, ::step],
            angles='xy', scale_units='xy', scale=0.5,
            color='b', width=0.002)
    ax.set_aspect('equal')  # MATLAB mantém proporção dos eixos
    ax.set_xlabel('i')
    ax.set_ylabel('j')

    path = calculate_path(start=np.array([2.5, 2.7]), goal=np.array([U.shape[1]-1, U.shape[0]-1]), U=U)

    # Plot do caminho
    ax.plot(path[:, 0], path[:, 1], 'r-', linewidth=2)

    plt.show()

#plot_potential()
plot_potential_field()
"""Editor simples de paredes retangulares para Gazebo Classic / SDF 1.7.

Uso:
    python editor_mapa_retangulos.py

Clique três vezes no desenho:
  1. início da primeira aresta (A);
  2. fim da primeira aresta (B);
  3. qualquer ponto do lado desejado (C).

A--B determina comprimento e orientação. A distância perpendicular de C à reta
A--B determina a profundidade; por isso paredes e salas podem ser orientadas em
qualquer direção. Cada retângulo é exportado como uma parede de espessura
configurável em um modelo SDF estático.
"""

from __future__ import annotations

import math
import re
import tkinter as tk
from dataclasses import dataclass
from pathlib import Path
from tkinter import messagebox, ttk
from xml.etree import ElementTree as ET


CANVAS_WIDTH = 900
CANVAS_HEIGHT = 650
DEFAULT_PIXELS_PER_METRE = 50.0
INTERSECTION_CLEARANCE_METRES = 1e-3
CONTACT_TOLERANCE_METRES = 1e-9


def indent_xml(element: ET.Element, level: int = 0) -> None:
    """Indenta XML sem depender de ET.indent (adicionado somente no Python 3.9)."""
    indentation = "\n" + "  " * level
    if len(element):
        if not element.text or not element.text.strip():
            element.text = indentation + "  "
        for child in element:
            indent_xml(child, level + 1)
        if not element[-1].tail or not element[-1].tail.strip():
            element[-1].tail = indentation
    if level and (not element.tail or not element.tail.strip()):
        element.tail = indentation


@dataclass(frozen=True)
class Rectangle:
    """Retângulo no sistema do mapa, em metros (eixo Y aponta para cima)."""

    centre_x: float
    centre_y: float
    length: float
    depth: float
    yaw: float


class MapEditor(tk.Tk):
    def __init__(self) -> None:
        super().__init__()
        self.title("Editor de mapa SDF — retângulos por três pontos")
        self.minsize(1000, 730)

        self.points: list[tuple[float, float]] = []
        self.rectangles: list[Rectangle] = []
        self.preview_point: tuple[float, float] | None = None
        self.preview_with_angle_snap = False
        self.pan_x = 0.0
        self.pan_y = 0.0
        self.pan_anchor: tuple[float, float] | None = None
        self.last_addition_note = ""

        self.scale_var = tk.StringVar(value=str(DEFAULT_PIXELS_PER_METRE))
        self.grid_var = tk.StringVar(value="0.5")
        self.height_var = tk.StringVar(value="1.0")
        self.model_name_var = tk.StringVar(value="mapa_retangulos")
        self.status_var = tk.StringVar(value="Clique no ponto A (início da aresta).")
        self.measurements_var = tk.StringVar(value="Inclinação: —   |   Largura: —   |   Espessura: —")
        self.mouse_position_var = tk.StringVar(value="Mouse: x = — m, y = — m")

        self._build_ui()
        self.scale_var.trace_add("write", lambda *_args: self._redraw())
        self.grid_var.trace_add("write", lambda *_args: self._redraw())
        self._redraw()

    def _build_ui(self) -> None:
        controls = ttk.Frame(self, padding=10)
        controls.pack(fill=tk.X)
        ttk.Label(controls, text="Modelo:").grid(row=0, column=0, sticky=tk.W)
        ttk.Entry(controls, textvariable=self.model_name_var, width=22).grid(row=0, column=1, padx=(4, 16))
        ttk.Label(controls, text="Escala (px/m):").grid(row=0, column=2, sticky=tk.W)
        ttk.Entry(controls, textvariable=self.scale_var, width=8).grid(row=0, column=3, padx=(4, 16))
        ttk.Label(controls, text="Grade (m):").grid(row=0, column=4, sticky=tk.W)
        ttk.Entry(controls, textvariable=self.grid_var, width=8).grid(row=0, column=5, padx=(4, 16))
        ttk.Label(controls, text="Altura (m):").grid(row=0, column=6, sticky=tk.W)
        ttk.Entry(controls, textvariable=self.height_var, width=8).grid(row=0, column=7, padx=(4, 16))

        buttons = ttk.Frame(self, padding=(10, 0, 10, 8))
        buttons.pack(fill=tk.X)
        ttk.Button(buttons, text="Desfazer último", command=self.undo).pack(side=tk.LEFT)
        ttk.Button(buttons, text="Cancelar pontos", command=self.cancel_points).pack(side=tk.LEFT, padx=6)
        ttk.Button(buttons, text="Limpar mapa", command=self.clear).pack(side=tk.LEFT)
        ttk.Button(buttons, text="Exportar modelo SDF 1.7", command=self.export).pack(side=tk.RIGHT)

        ttk.Label(self, textvariable=self.measurements_var, padding=(12, 0, 12, 7)).pack(anchor=tk.W)
        ttk.Label(self, textvariable=self.mouse_position_var, padding=(12, 0, 12, 7)).pack(anchor=tk.W)

        self.canvas = tk.Canvas(self, width=CANVAS_WIDTH, height=CANVAS_HEIGHT, bg="#f9fafb", highlightthickness=0)
        self.canvas.pack(fill=tk.BOTH, expand=True, padx=10, pady=(0, 4))
        self.canvas.bind("<Button-1>", self.on_click)
        self.canvas.bind("<Motion>", self.on_motion)
        # Windows e macOS enviam MouseWheel; a maioria dos ambientes Linux/X11
        # envia Button-4 e Button-5 para a roda do mouse.
        self.canvas.bind("<MouseWheel>", self.on_mouse_wheel)
        self.canvas.bind("<Button-4>", lambda event: self.zoom_at(event, 1))
        self.canvas.bind("<Button-5>", lambda event: self.zoom_at(event, -1))
        # Botões do meio e direito permitem navegar sem interferir no clique de desenho.
        for button in (2, 3):
            self.canvas.bind(f"<ButtonPress-{button}>", self.start_pan)
            self.canvas.bind(f"<B{button}-Motion>", self.pan)
            self.canvas.bind(f"<ButtonRelease-{button}>", self.stop_pan)
        self.canvas.bind("<Leave>", self.on_mouse_leave)

        ttk.Label(self, textvariable=self.status_var, padding=(12, 4, 12, 10)).pack(anchor=tk.W)

    def pixels_per_metre(self) -> float:
        try:
            value = float(self.scale_var.get().replace(",", "."))
            if value <= 0:
                raise ValueError
            return value
        except ValueError as exc:
            raise ValueError("A escala deve ser um número positivo.") from exc

    def grid_size_metres(self) -> float:
        try:
            value = float(self.grid_var.get().replace(",", "."))
            if value <= 0:
                raise ValueError
            return value
        except ValueError as exc:
            raise ValueError("O tamanho da grade deve ser um número positivo.") from exc

    def selection_step_metres(self) -> float:
        """Passo de precisão: um quarto de cada célula da grade."""
        return self.grid_size_metres() / 4

    def to_map(self, x: float, y: float) -> tuple[float, float]:
        scale = self.pixels_per_metre()
        # A origem é o centro da tela para que coordenadas negativas também sejam naturais.
        return (
            (x - self.canvas.winfo_width() / 2 - self.pan_x) / scale,
            (self.canvas.winfo_height() / 2 + self.pan_y - y) / scale,
        )

    def to_canvas(self, x: float, y: float) -> tuple[float, float]:
        scale = self.pixels_per_metre()
        return (
            self.canvas.winfo_width() / 2 + self.pan_x + x * scale,
            self.canvas.winfo_height() / 2 + self.pan_y - y * scale,
        )

    def start_pan(self, event: tk.Event) -> None:
        self.pan_anchor = (event.x, event.y)
        self.canvas.configure(cursor="fleur")

    def pan(self, event: tk.Event) -> None:
        if self.pan_anchor is None:
            return
        self.pan_x += event.x - self.pan_anchor[0]
        self.pan_y += event.y - self.pan_anchor[1]
        self.pan_anchor = (event.x, event.y)
        self._redraw()

    def stop_pan(self, _event: tk.Event) -> None:
        self.pan_anchor = None
        self.canvas.configure(cursor="")

    def on_mouse_wheel(self, event: tk.Event) -> None:
        """Aplica zoom no ponto sob o cursor, mantendo esse ponto imóvel na tela."""
        self.zoom_at(event, event.delta)

    def zoom_at(self, event: tk.Event, delta: int) -> None:
        """Lógica comum de zoom para eventos de roda do Windows, macOS e Linux."""
        try:
            map_x, map_y = self.to_map(event.x, event.y)
            old_scale = self.pixels_per_metre()
        except ValueError:
            return
        if delta == 0:
            return
        factor = 1.1 if delta > 0 else 1 / 1.1
        new_scale = min(500.0, max(10.0, old_scale * factor))
        if math.isclose(new_scale, old_scale):
            return
        self.pan_x = event.x - self.canvas.winfo_width() / 2 - map_x * new_scale
        self.pan_y = event.y - self.canvas.winfo_height() / 2 + map_y * new_scale
        self.scale_var.set(f"{new_scale:.3f}".rstrip("0").rstrip("."))
        self._redraw()

    def on_click(self, event: tk.Event) -> None:
        try:
            point = self.to_map(event.x, event.y)
            point = self.snap_selected_point(point, self.control_pressed(event))
            if len(self.points) <= 1:
                point = self.snap_to_existing_boundary(point)
        except ValueError as exc:
            messagebox.showerror("Configuração inválida", str(exc))
            return
        self.points.append(point)
        if len(self.points) == 3:
            rectangle = self.rectangle_from_points(*self.points)
            if rectangle is None:
                messagebox.showwarning("Retângulo inválido", "A e B precisam ser pontos diferentes; C deve ficar fora da reta A–B.")
            else:
                limited = self.limit_rectangle_to_intersection(*self.points)
                if limited is None:
                    self.last_addition_note = "O retângulo toca um corpo existente na própria aresta inicial e não foi adicionado."
                else:
                    self.rectangles.append(limited)
                    self.last_addition_note = "Retângulo limitado antes da interseção." if limited.depth < rectangle.depth - INTERSECTION_CLEARANCE_METRES else ""
            self.points.clear()
        self._update_status()
        self._redraw()

    @staticmethod
    def rectangle_from_points(a: tuple[float, float], b: tuple[float, float], c: tuple[float, float]) -> Rectangle | None:
        dx, dy = b[0] - a[0], b[1] - a[1]
        length = math.hypot(dx, dy)
        if length < 1e-8:
            return None
        ux, uy = dx / length, dy / length
        # Normal à esquerda de A->B. O sinal mantém o lado escolhido pelo ponto C.
        nx, ny = -uy, ux
        depth = (c[0] - a[0]) * nx + (c[1] - a[1]) * ny
        if abs(depth) < 1e-8:
            return None
        centre_x = (a[0] + b[0]) / 2 + nx * depth / 2
        centre_y = (a[1] + b[1]) / 2 + ny * depth / 2
        return Rectangle(centre_x, centre_y, length, abs(depth), math.atan2(dy, dx))

    @staticmethod
    def control_pressed(event: tk.Event) -> bool:
        """Retorna se Ctrl estava pressionado no evento Tk (máscara Control)."""
        return bool(event.state & 0x0004)

    @staticmethod
    def snap_to_15_degrees(origin: tuple[float, float], point: tuple[float, float]) -> tuple[float, float]:
        """Mantém a distância A--B e arredonda a direção para incrementos de 15°."""
        dx, dy = point[0] - origin[0], point[1] - origin[1]
        distance = math.hypot(dx, dy)
        if distance < 1e-8:
            return point
        increment = math.radians(15)
        angle = round(math.atan2(dy, dx) / increment) * increment
        return (origin[0] + distance * math.cos(angle), origin[1] + distance * math.sin(angle))

    def snap_selected_point(self, point: tuple[float, float], angular_snap: bool) -> tuple[float, float]:
        """Encaixa A, B e C na precisão de 1/4 da grade.

        A é encaixado à malha. Para B, a distância até A é um múltiplo do
        passo, mantendo a direção livre (ou a cada 15° com Ctrl). Para C, a
        profundidade perpendicular a A--B é um múltiplo do mesmo passo.
        """
        step = self.selection_step_metres()
        if not self.points:
            return (round(point[0] / step) * step, round(point[1] / step) * step)

        a = self.points[0]
        if len(self.points) == 1:
            dx, dy = point[0] - a[0], point[1] - a[1]
            distance = round(math.hypot(dx, dy) / step) * step
            if distance < 1e-8:
                return a
            angle = math.atan2(dy, dx)
            if angular_snap:
                increment = math.radians(15)
                angle = round(angle / increment) * increment
            return (a[0] + distance * math.cos(angle), a[1] + distance * math.sin(angle))

        b = self.points[1]
        dx, dy = b[0] - a[0], b[1] - a[1]
        length = math.hypot(dx, dy)
        if length < 1e-8:
            return point
        nx, ny = -dy / length, dx / length
        raw_depth = (point[0] - a[0]) * nx + (point[1] - a[1]) * ny
        depth = round(raw_depth / step) * step
        # C é exibido sobre a perpendicular de A para tornar o encaixe claro.
        return (a[0] + nx * depth, a[1] + ny * depth)

    @staticmethod
    def closest_point_on_segment(
        point: tuple[float, float], start: tuple[float, float], end: tuple[float, float]
    ) -> tuple[float, float]:
        """Retorna a projeção de um ponto no segmento, limitada às extremidades."""
        dx, dy = end[0] - start[0], end[1] - start[1]
        length_squared = dx * dx + dy * dy
        if length_squared < 1e-16:
            return start
        fraction = ((point[0] - start[0]) * dx + (point[1] - start[1]) * dy) / length_squared
        fraction = min(1.0, max(0.0, fraction))
        return (start[0] + fraction * dx, start[1] + fraction * dy)

    def snap_to_existing_boundary(self, point: tuple[float, float]) -> tuple[float, float]:
        """Encaixa A/B na borda mais próxima de um retângulo já desenhado."""
        if not self.rectangles:
            return point
        # A tolerância visual não excede metade do passo de construção.
        tolerance = min(self.selection_step_metres() / 2, 10 / self.pixels_per_metre())
        closest: tuple[float, float] | None = None
        closest_distance = tolerance
        for rectangle in self.rectangles:
            corners = self.rectangle_corners(rectangle)
            for index, start in enumerate(corners):
                candidate = self.closest_point_on_segment(point, start, corners[(index + 1) % 4])
                distance = math.dist(point, candidate)
                if distance <= closest_distance:
                    closest, closest_distance = candidate, distance
        return closest if closest is not None else point

    def snapped_preview_point(self) -> tuple[float, float] | None:
        if self.preview_point is None:
            return None
        point = self.snap_selected_point(self.preview_point, self.preview_with_angle_snap)
        # A e B podem tocar outros retângulos; C continua definindo somente a
        # profundidade perpendicular e, portanto, não recebe este encaixe.
        return self.snap_to_existing_boundary(point) if len(self.points) <= 1 else point

    @staticmethod
    def rectangle_corners(rectangle: Rectangle) -> list[tuple[float, float]]:
        """Retorna os quatro vértices de um retângulo orientado."""
        ux, uy = math.cos(rectangle.yaw), math.sin(rectangle.yaw)
        nx, ny = -uy, ux
        half_l, half_d = rectangle.length / 2, rectangle.depth / 2
        return [
            (rectangle.centre_x + sx * half_l * ux + sy * half_d * nx, rectangle.centre_y + sx * half_l * uy + sy * half_d * ny)
            for sx, sy in ((-1, -1), (1, -1), (1, 1), (-1, 1))
        ]

    @staticmethod
    def rectangles_intersect(first: Rectangle, second: Rectangle) -> bool:
        """Teste SAT para retângulos com qualquer inclinação; contato de borda é permitido."""
        first_corners = MapEditor.rectangle_corners(first)
        second_corners = MapEditor.rectangle_corners(second)
        axes = (
            (math.cos(first.yaw), math.sin(first.yaw)),
            (-math.sin(first.yaw), math.cos(first.yaw)),
            (math.cos(second.yaw), math.sin(second.yaw)),
            (-math.sin(second.yaw), math.cos(second.yaw)),
        )
        for axis_x, axis_y in axes:
            first_values = [x * axis_x + y * axis_y for x, y in first_corners]
            second_values = [x * axis_x + y * axis_y for x, y in second_corners]
            # Contato de borda/vértice não é interseção. A pequena tolerância
            # evita que arredondamentos impeçam começar em uma extremidade.
            if (
                max(first_values) <= min(second_values) + CONTACT_TOLERANCE_METRES
                or max(second_values) <= min(first_values) + CONTACT_TOLERANCE_METRES
            ):
                return False
        return True

    def limit_rectangle_to_intersection(
        self, a: tuple[float, float], b: tuple[float, float], c: tuple[float, float]
    ) -> Rectangle | None:
        """Limita a profundidade do novo retângulo antes da primeira interseção.

        A base A--B fica inalterada. A caixa cresce apenas para o lado apontado
        por C; uma busca binária encontra a maior profundidade sem colisão e
        aplica uma folga de 1e-3 m (1 mm) antes do contato.
        """
        candidate = self.rectangle_from_points(a, b, c)
        if candidate is None or not any(self.rectangles_intersect(candidate, existing) for existing in self.rectangles):
            return candidate

        dx, dy = b[0] - a[0], b[1] - a[1]
        length = math.hypot(dx, dy)
        if length < 1e-12:
            return None
        nx, ny = -dy / length, dx / length
        signed_depth = (c[0] - a[0]) * nx + (c[1] - a[1]) * ny
        direction = 1 if signed_depth >= 0 else -1
        requested_depth = abs(signed_depth)

        def rectangle_at(depth: float) -> Rectangle | None:
            point = (a[0] + nx * direction * depth, a[1] + ny * direction * depth)
            return self.rectangle_from_points(a, b, point)

        low, high = 0.0, requested_depth
        for _ in range(64):
            middle = (low + high) / 2
            probe = rectangle_at(middle)
            if probe and any(self.rectangles_intersect(probe, existing) for existing in self.rectangles):
                high = middle
            else:
                low = middle

        # A tolerância usada no teste é compensada aqui; a folga física final
        # continua sendo exatamente 1 mm antes da interseção real.
        safe_depth = max(0.0, low - INTERSECTION_CLEARANCE_METRES - CONTACT_TOLERANCE_METRES)
        if safe_depth <= INTERSECTION_CLEARANCE_METRES:
            return None
        return rectangle_at(safe_depth)

    def on_motion(self, event: tk.Event) -> None:
        try:
            point = self.to_map(event.x, event.y)
            self.mouse_position_var.set(f"Mouse: x = {point[0]:.3f} m, y = {point[1]:.3f} m")
            self.preview_with_angle_snap = len(self.points) == 1 and self.control_pressed(event)
            self._set_preview(point)
        except ValueError:
            self._set_preview(None)

    def on_mouse_leave(self, _event: tk.Event) -> None:
        self.mouse_position_var.set("Mouse: x = — m, y = — m")
        self._set_preview(None)

    def _set_preview(self, point: tuple[float, float] | None) -> None:
        self.preview_point = point
        self._redraw()

    def _draw_rectangle(self, rectangle: Rectangle, outline: str, fill: str = "") -> None:
        corners = self.rectangle_corners(rectangle)
        coords = [value for point in corners for value in self.to_canvas(*point)]
        self.canvas.create_polygon(coords, outline=outline, fill=fill, width=2)

    def _redraw(self) -> None:
        self.canvas.delete("all")
        try:
            centre_x, centre_y = self.to_canvas(0, 0)
            self._draw_grid(centre_x, centre_y)
            self.canvas.create_line(0, centre_y, self.canvas.winfo_width(), centre_y, fill="#d1d5db")
            self.canvas.create_line(centre_x, 0, centre_x, self.canvas.winfo_height(), fill="#d1d5db")
            for rectangle in self.rectangles:
                self._draw_rectangle(rectangle, "#1d4ed8", "#bfdbfe")
            if len(self.points) == 1 and self.preview_point:
                point = self.snapped_preview_point()
                if point:
                    self.canvas.create_line(*self.to_canvas(*self.points[0]), *self.to_canvas(*point), fill="#64748b", dash=(5, 4))
            elif len(self.points) == 2 and self.preview_point:
                point = self.snapped_preview_point()
                preview = self.limit_rectangle_to_intersection(self.points[0], self.points[1], point) if point else None
                if preview:
                    self._draw_rectangle(preview, "#64748b", "#e2e8f0")
                self.canvas.create_line(*self.to_canvas(*self.points[0]), *self.to_canvas(*self.points[1]), fill="#475569", width=2)
            for index, point in enumerate(self.points, start=1):
                x, y = self.to_canvas(*point)
                self.canvas.create_oval(x - 4, y - 4, x + 4, y + 4, fill="#dc2626", outline="")
                self.canvas.create_text(x + 10, y - 10, text="ABC"[index - 1], fill="#991b1b")
        except ValueError:
            pass
        self._update_measurements()

    def _update_measurements(self) -> None:
        """Exibe medidas da prévia; quando ela não existe, mostra o último retângulo."""
        rectangle: Rectangle | None = None
        try:
            preview = self.snapped_preview_point()
        except ValueError:
            preview = None
        if len(self.points) == 2 and preview:
            rectangle = self.limit_rectangle_to_intersection(self.points[0], self.points[1], preview)
        elif not self.points and self.rectangles:
            rectangle = self.rectangles[-1]

        if rectangle:
            angle = math.degrees(rectangle.yaw)
            self.measurements_var.set(
                f"Inclinação: {angle:.1f}°   |   Largura: {rectangle.length:.2f} m   |   Espessura: {rectangle.depth:.2f} m"
            )
            return

        if len(self.points) == 1 and self.preview_point:
            if preview is None:
                self.measurements_var.set("Inclinação: —   |   Largura: —   |   Espessura: —")
                return
            point = preview
            dx, dy = point[0] - self.points[0][0], point[1] - self.points[0][1]
            width = math.hypot(dx, dy)
            if width >= 1e-8:
                angle = math.degrees(math.atan2(dy, dx))
                self.measurements_var.set(f"Inclinação: {angle:.1f}°   |   Largura: {width:.2f} m   |   Espessura: aguarda ponto C")
                return

        self.measurements_var.set("Inclinação: —   |   Largura: —   |   Espessura: —")

    def _draw_grid(self, centre_x: float, centre_y: float) -> None:
        """Desenha uma grade em metros, sempre alinhada a (0, 0) do mapa."""
        spacing = self.grid_size_metres() * self.pixels_per_metre()
        if spacing < 3:  # Evita sobrecarregar o canvas quando a grade é muito densa.
            return
        width, height = self.canvas.winfo_width(), self.canvas.winfo_height()
        color = "#e5e7eb"
        start_x = centre_x % spacing
        start_y = centre_y % spacing
        x = start_x
        while x <= width:
            self.canvas.create_line(x, 0, x, height, fill=color)
            x += spacing
        y = start_y
        while y <= height:
            self.canvas.create_line(0, y, width, y, fill=color)
            y += spacing

    def _update_status(self) -> None:
        prompts = (
            "Clique no ponto A (início da aresta).",
            "Clique no ponto B (fim da aresta). Segure Ctrl para encaixar a inclinação em múltiplos de 15°.",
            "Clique no ponto C, no lado que define a profundidade.",
        )
        note = f" {self.last_addition_note}" if self.last_addition_note else ""
        self.status_var.set(f"{prompts[len(self.points)]} Retângulos: {len(self.rectangles)}.{note}")

    def undo(self) -> None:
        if self.points:
            self.points.pop()
        elif self.rectangles:
            self.rectangles.pop()
        self._update_status()
        self._redraw()

    def cancel_points(self) -> None:
        self.points.clear()
        self.last_addition_note = ""
        self._update_status()
        self._redraw()

    def clear(self) -> None:
        if self.rectangles and not messagebox.askyesno("Limpar mapa", "Remover todos os retângulos?"):
            return
        self.rectangles.clear()
        self.points.clear()
        self.last_addition_note = ""
        self._update_status()
        self._redraw()

    def export(self) -> None:
        if not self.rectangles:
            messagebox.showwarning("Nada para exportar", "Desenhe pelo menos um retângulo antes de exportar.")
            return
        try:
            height = float(self.height_var.get().replace(",", "."))
            if height <= 0:
                raise ValueError
        except ValueError:
            messagebox.showerror("Altura inválida", "A altura deve ser um número positivo.")
            return
        safe_name = re.sub(r"[^A-Za-z0-9_-]+", "_", self.model_name_var.get().strip()).strip("_")
        if not safe_name:
            messagebox.showerror("Nome inválido", "Informe um nome de modelo válido.")
            return
        project_dir = Path(__file__).resolve().parent
        model_dir = project_dir / "models" / safe_name
        output_path = model_dir / "model.sdf"
        world_path = project_dir / "models" / f"{safe_name}.world"
        try:
            model_dir.mkdir(parents=True, exist_ok=True)
            self.write_sdf(output_path, safe_name, height)
            self.write_model_config(model_dir / "model.config", safe_name)
            self.write_world(world_path, safe_name)
        except (OSError, ET.ParseError) as exc:
            messagebox.showerror("Falha ao exportar", f"Os arquivos não foram salvos em:\n{output_path}\n\nDetalhe: {exc}")
            return
        messagebox.showinfo(
            "Exportação concluída",
            f"Modelo salvo em:\n{output_path}\n\nTambém foram criados:\n{output_path.parent / 'model.config'}\n{world_path}",
        )

    def write_sdf(self, path: Path, model_name: str, height: float) -> None:
        sdf = ET.Element("sdf", version="1.7")
        model = ET.SubElement(sdf, "model", name=model_name)
        ET.SubElement(model, "static").text = "true"
        for index, rectangle in enumerate(self.rectangles, start=1):
            link = ET.SubElement(model, "link", name=f"wall_{index}")
            ET.SubElement(link, "pose").text = f"{rectangle.centre_x:.6f} {rectangle.centre_y:.6f} {height / 2:.6f} 0 0 {rectangle.yaw:.6f}"
            for tag, name in (("visual", f"wall_{index}_visual"), ("collision", f"wall_{index}_collision")):
                element = ET.SubElement(link, tag, name=name)
                geometry = ET.SubElement(element, "geometry")
                box = ET.SubElement(geometry, "box")
                # As duas dimensões da base são exatamente as medidas escolhidas
                # no canvas: A--B e a profundidade perpendicular definida por C.
                ET.SubElement(box, "size").text = f"{rectangle.length:.6f} {rectangle.depth:.6f} {height:.6f}"
                if tag == "visual":
                    material = ET.SubElement(element, "material")
                    ET.SubElement(material, "ambient").text = "0.55 0.55 0.55 1"
                    ET.SubElement(material, "diffuse").text = "0.70 0.70 0.70 1"
        indent_xml(sdf)
        ET.ElementTree(sdf).write(path, encoding="utf-8", xml_declaration=True)

    @staticmethod
    def write_model_config(path: Path, model_name: str) -> None:
        config = ET.Element("model")
        ET.SubElement(config, "name").text = model_name
        ET.SubElement(config, "version").text = "1.0"
        ET.SubElement(config, "sdf", version="1.7").text = "model.sdf"
        indent_xml(config)
        ET.ElementTree(config).write(path, encoding="utf-8", xml_declaration=True)

    @staticmethod
    def write_world(path: Path, model_name: str) -> None:
        """Cria um mundo Gazebo que carrega o modelo pelo URI padrão do Gazebo."""
        sdf = ET.Element("sdf", version="1.7")
        world = ET.SubElement(sdf, "world", name=f"{model_name}_world")
        for uri in ("model://ground_plane", "model://sun"):
            include = ET.SubElement(world, "include")
            ET.SubElement(include, "uri").text = uri
        include = ET.SubElement(world, "include")
        ET.SubElement(include, "uri").text = f"model://{model_name}"
        ET.SubElement(include, "pose").text = "0 0 0 0 0 0"
        scene = ET.SubElement(world, "scene")
        ET.SubElement(scene, "shadows").text = "false"
        indent_xml(sdf)
        ET.ElementTree(sdf).write(path, encoding="utf-8", xml_declaration=True)


if __name__ == "__main__":
    MapEditor().mainloop()

import os
from pathlib import Path

import pyvista as pv

# Run from CRAFT-hand-MJCF root directory

STL_DIR = Path("meshes/")
OUT_DIR = Path("use/output/stl_images/")


def save_stl_to_image(stl_path, output_image_path):
    # 1. Load the STL file
    mesh = pv.read(stl_path)

    # 2. Set up the plotter off-screen (so a window doesn't pop up)
    plotter = pv.Plotter(off_screen=True)

    # 3. Add the mesh with your preferred visual settings
    plotter.add_mesh(mesh, color="lightblue", show_edges=True, edge_color="black")

    # Optional: Set a clean background color (default is dark gray)
    plotter.set_background("white")

    # 4. Position the camera (optional: isometric view)
    plotter.camera_position = "iso"
    plotter.camera.zoom(1.2)

    # 5. Take the screenshot and save (supports .png or .jpg)
    plotter.screenshot(output_image_path)

    # 6. Clean up memory
    plotter.close()


if __name__ == "__main__":
    os.makedirs(OUT_DIR, exist_ok=True)
    for stl_path in sorted(STL_DIR.glob("*.stl")):
        output_image_path = OUT_DIR / stl_path.name.replace(".stl", ".png")
        save_stl_to_image(str(stl_path), str(output_image_path))

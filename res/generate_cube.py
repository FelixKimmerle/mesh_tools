import meshio
import numpy as np

# Define the vertices
points = np.array([
    [0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [1.0, 1.0, 0.0], [0.0, 1.0, 0.0],
    [0.0, 0.0, 1.0], [1.0, 0.0, 1.0], [1.0, 1.0, 1.0], [0.0, 1.0, 1.0]
])

# Define the cell (using meshio's naming convention for a hexahedron)
cells = [
    ("hexahedron", [[0, 1, 2, 3, 4, 5, 6, 7]])
]

# Create and write the mesh
mesh = meshio.Mesh(points, cells)
mesh.write("cube_meshio.vtu")

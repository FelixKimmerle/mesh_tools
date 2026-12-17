"""The eddy current drivers: each formulation written out step by step from the building blocks.

    eddy3d_hpsi   Maxwell-Calderon in the conductors, magnetic scalar potential psi in the air
    eddy3d_ephi   E-based BEM-BEM coupling (Hiptmair 2007, Kielhorn 2014)
    eddy3d_compare  both on the same scene, compared on gauge-invariant quantities

Every driver is a module with run(...) (returns a mesh_bem.EddySolution) and a command line
(python -m mesh_bem.drivers.<name> --help). The C++ drivers with the same steps are in
mesh_bem.cpp_drivers.
"""

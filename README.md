# RigLab 0.1
Static browser prototype, no dependencies or build step. Run `python -m http.server 8000` in this directory and open http://localhost:8000. Upload the entire directory to any static web host. ES modules require HTTP rather than opening index.html directly.

Implemented: seven tabs, local parameter storage, concept 1 schematic, equal-pressure static support and linearised modal stiffness. No dynamic solver, 3D, optimisation or concept 2 physics yet. The initial pressures are illustrative, not equilibrium solutions. Pitch/roll and heave/warp are equal in the idealised displacement-coordinate model; physical angular stiffness requires wheelbase/track geometry. The model assumes positive compression reduces the upper chamber and increases the annular chamber; each diagonal contains two independent gas circuits. Absolute pressure is used for stiffness, gauge pressure for support. Not validated for real vehicle design.

## v0.2
Vehicle and Test Lab now include an offline canvas perspective rig with orbit, zoom, prescribed heave/pitch/roll/warp/single-wheel motion, amplitude, frequency and pause. This is a kinematic illustration, not a dynamic solver. No external dependencies. Upload the contents of this folder to the GitHub Pages root, replacing existing files.

# RigLab engineering prototype
Upload the contents of this folder to GitHub Pages. No build step. Run `node model.test.js` for original static checks.
Seven tabs, 7-DOF vertical dynamics, approximate pneumatic flow, experimental massless nested stage, baseline suspension, prescribed acceleration and road tests, plots and random-search worker. Not a validated engineering tool. Reference ride height is held by an implicit static preload; support mismatch is reported. No lateral/yaw dynamics, camber or tyre grip model, ISO compliance, exact compressible flow, thermal model, physical nested cylinder validation, arbitrary circuit editor or frequency-response analysis. Concept 2 uses instantaneous V2/V3 pressure equalisation; pipe/port values do not affect it. Optimiser is a weighted random search, not Pareto or guaranteed optimal. Pressure/travel limits are penalties, not hard constraints. Browser testing outstanding. 

## Conventional reference
Independent axle spring rates, compression/rebound damping, spring/damper motion ratios and wheel-equivalent anti-roll coupling. Default values are illustrative, not calibrated to a specific production car. In Suspension Designer select Conventional; in Test Lab select Conventional to run the same tests. The mechanical schematic is functional, not a detailed linkage model.

## Watch Demo
A 145-second, seven-chapter interactive tutorial with browser narration, captions, chapter navigation, timeline, fullscreen and simulated comparisons. Uses fixed default vehicle settings, not the user's saved configuration. Camera orbit and repeated six-second simulation playback are illustrative. No live airflow direction is inferred. Concept 2 remains experimental. Browser speech and fullscreen support vary.

## Phase 5
Upload the extracted contents at repository root, preserving src and riglab-physics paths. Watch Demo uses the Phase 2 harmonic solver, not the legacy transient solver. The Test Lab has a separate harmonic comparison button; legacy transient and optimiser remain experimental. The demo uses original geometry for harmonic illustrations and separate Phase 4 aggregate optimisation results (with parallel dampers). No claim of adaptive control validation. Concept 2 remains in the legacy research interface. Browser visual testing outstanding.

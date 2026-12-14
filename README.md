# VMD Pelican Riding a Bicycle (`pelican_bicycle_multiframe.tcl`)

A self-contained **VMD (Visual Molecular Dynamics)** Tcl script that builds and animates a 24-frame 3D **pelican riding a bicycle** using only VMD's native 3D `graphics` primitives (`sphere`, `cylinder`, `trinorm`) — without loading a single atom or molecular coordinate file.

Created with an AI coding agent running inside the **`omp`** agent harness via an iterative procedural-modeling and visual-verification loop.

<p align="center">
  <img src="pelican_bicycle.gif" alt="24-frame animated 3D pelican riding a bicycle in VMD" width="720">
</p>

---

## Multi-Angle Ray-Traced Views (`TachyonInternal`)

| 3/4 Orthographic View | Side Profile (2-Bone IK & Drivetrain) | Front 3/4 View (Handlebar Grip & Gular Pouch) |
| :---: | :---: | :---: |
| <img src="view_3quarter.png" alt="3/4 view" width="280"> | <img src="view_side.png" alt="Side view" width="280"> | <img src="view_front3q.png" alt="Front 3/4 view" width="280"> |

---

## Quick Start

### 1. Launch Directly from the Command Line

```bash
vmd -e pelican_bicycle_multiframe.tcl
```

### 2. Or Source Inside VMD Tk Console

```tcl
source pelican_bicycle_multiframe.tcl
```

### 3. Playback & Export Controls

Once loaded, the script creates a 24-frame molecule (`Pelican_Riding_Bicycle`, Frames `0`–`23`) and hooks directly into VMD's timeline state variable `::vmd_frame($gid)`:

- **Interactive Timeline**: Drag the frame slider or click the native **Play** button at the bottom of the **VMD Main** window.
- **Tcl Console Playback**:
  ```tcl
  ::PelicanBike::play 3      ;# Play 3 full pedaling cycles
  animate goto 12            ;# Jump to a specific frame (0..23)
  ```
- **Movie Export**: Open **Extensions → Visualization → Movie Maker**, select **Trajectory** mode, and export directly to GIF or video.
- **Batch Ray-Traced Views**:
  ```bash
  vmd -e render_views.tcl
  ```

---

## Technical Architecture

VMD is designed for molecular trajectories (`PDB`, `DCD`, `XTC`), and its low-level `graphics` subsystem only exposes raw geometric primitives (`sphere`, `cylinder`, `trinorm`) with no built-in scene graph, NURBS surfaces, skeletal rigging, or per-frame graphics timeline. To turn VMD into a smooth 3D character animation engine, `pelican_bicycle_multiframe.tcl` implements four layers in pure Tcl (`::PelicanBike` namespace):

### 1. Procedural Surface Generators (`sphere` / `cylinder` / `trinorm`)

- **3D Cubic Bézier Swept Tubes (`draw_bezier_tube`)**: Evaluates cubic Bézier curves $\mathbf{B}(t)$ and their analytical tangents $\mathbf{B}'(t)$, propagates a local orthonormal frame $(\mathbf{t}, \mathbf{n}, \mathbf{b})$ along the spine, and tessellates elliptical cross-sections with cosine-eased radii $(r_x(t), r_z(t))$ and analytical vertex normals into `trinorm` triangle strips. Used for the pelican's S-curved neck, long upper beak, hooked nail tip, mandibular rim, wings, leather saddle, and swept-back handlebars.
- **Oriented Analytical Ellipsoids (`draw_ellipsoid`)**: Parameterizes arbitrary 3D ellipsoids along custom orthonormal axes $(\hat{\mathbf{u}}, \hat{\mathbf{v}}, \hat{\mathbf{w}})$ with exact gradient normals $\nabla F / \|\nabla F\|$ for smooth Phong shading on the torso, head, red cycling cap, and the blue fish peeking out of the pouch.
- **Parametric Pleated Gular Pouch (`build_gular_pouch`)**: Constructs an $18 \times 12$ $(u, v)$ surface grid with longitudinal pleats ($\cos(6\theta)$) and phase-coupled elastic sway (`pouch_sway`), computing finite-difference surface normals ($\partial_u \mathbf{p} \times \partial_v \mathbf{p}$) across every quad.
- **Parametric Torus & Frustum Meshes (`draw_torus_xy`, `draw_frustum`, `draw_capsule`)**: Generates tires, wheel rims, chainring, rear cog, tapered feathers, bicycle stays/fork blades, and webbed toes.

### 2. Planar 2-Bone Inverse Kinematics (`solve_leg_ik`)

As the crankset rotates by phase angle $\phi_f = 2\pi f / N$ ($N = 24$), the left and right pedals trace circular paths of radius $L_{\text{crank}} = 1.06$ around the bottom bracket $(-0.60, -0.30, 0)$. For each leg, given the fixed hip joint $\mathbf{p}_{\text{hip}}$, moving ankle target $\mathbf{p}_{\text{ankle}}(\phi_f)$, thigh length $L_1 = 2.65$, and tibiotarsus/shank length $L_2 = 2.55$, the solver applies the law of cosines in the sagittal ($XY$) plane:

$$D = \|\mathbf{p}_{\text{ankle}} - \mathbf{p}_{\text{hip}}\|_{xy}, \quad a = \frac{L_1^2 - L_2^2 + D^2}{2D}, \quad h = \sqrt{\max(0, L_1^2 - a^2)}$$

$$\mathbf{p}_{\text{knee}} = \mathbf{p}_{\text{hip}} + a\,\hat{\mathbf{u}} + h\,\hat{\mathbf{n}}$$

This keeps the knees bending forward naturally while the four-toed webbed feet stay planted on the rotating pedal cages throughout all 24 frames.

### 3. Static / Dynamic Display-List Partitioning & Frame Pre-Compilation

Recomputing trigonometric meshes in Tcl on every frame would stall the VMD event loop. Instead, `::PelicanBike::build` partitions the ~2,960 3D primitives per frame into:

1. **Resident Static Geometry (`build_bicycle_static` + `build_pelican_static`)**: Drawn once into VMD's OpenGL display list (diamond frame, fenders, saddle, handlebars, bell, tires/rims, chain loop, pelican torso, neck, head, cap, upper beak, and wings). The boundary index is saved in `static_count`.
2. **Pre-Compiled Dynamic Frame Procedures (`_draw_frame_0` .. `_draw_frame_23`)**: During startup, a command recorder (`begin_record` / `end_record`) intercepts all dynamic `graphics` calls for each phase angle $\phi_f$ — rotating 36-lug tire treads, valve stems, 12 cross-laced spokes, spoke reflectors, scrolling road dashes, 5-arm chainring spider, cranks, pedals, 2-bone IK legs/feet, breathing gular pouch, wagging tail feathers, and wiggling fish tail — and compiles them into loop-free Tcl procedures `::PelicanBike::_draw_frame_$f`.

### 4. Native VMD Timeline Synchronization (`::vmd_frame` Trace)

The script creates a 0-atom molecule (`mol new`), duplicates 24 frames (`animate dup`), and attaches a Tcl write trace to `::vmd_frame($gid)`:

```tcl
trace add variable ::vmd_frame($gid) write ::PelicanBike::on_frame_trace
```

Whenever VMD advances a frame (via the GUI slider, Play button, `animate goto`, or Movie Maker), `show_frame` freezes viewport redraws (`display update off`), deletes only the dynamic graphics IDs (`[lrange [graphics $gid list] $static_count end]`), executes the pre-compiled `::PelicanBike::_draw_frame_$idx`, and flushes the frame (`display update on`) with zero flicker.

---

## Repository Contents

| File | Description |
| :--- | :--- |
| `pelican_bicycle_multiframe.tcl` | Main self-contained VMD Tcl script (24-frame trajectory animation + procedural 3D geometry + 2-bone IK) |
| `render_views.tcl` | Batch script to render 3 orthographic camera angles via VMD's built-in `TachyonInternal` ray tracer |
| `pelican_bicycle.gif` | 24-frame animated GIF exported from VMD |
| `view_3quarter.png` | Ray-traced 3/4 view (`1200x900`) |
| `view_side.png` | Ray-traced side profile view (`1200x900`) |
| `view_front3q.png` | Ray-traced front 3/4 view (`1200x900`) |

---

## License

Released under the [MIT License](LICENSE).

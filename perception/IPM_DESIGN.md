# Inverse Perspective Mapping (IPM) & Bird's-Eye View (BEV) Architecture & Design

> **Document Version**: 0.2.0  
> **Status**: Verified Prototype (Pixel-Calibrated; Physical Scale Uncalibrated)  
> **Target Platform**: Raspberry Pi 5 (Ubuntu 24.04.5 LTS, OpenCV 4.6.0 headless, Python 3.12.3)  
> **Subsystem**: Camera Perception (`robo/perception/`)  
> **Primary Author**: Perception Engineer  
> **Reviewer / Integration Lead**: Pratik (Vehicle Control & Firmware Lead)

---

## 1. Executive Summary & Purpose

In autonomous mobile robotics, standard forward-facing cameras capture ground features (such as lane boundaries, road markers, and obstacles) under perspective projection. Perspective projection causes parallel lines on the road to converge toward a vanishing point, introduces non-linear perspective foreshortening (objects further away appear smaller per unit ground distance), and distorts spatial relationships.

**Inverse Perspective Mapping (IPM)** is a projective geometric transformation that re-projects image pixels from the camera's perspective view into an orthographic, top-down **Bird's-Eye View (BEV)** representing the road plane ($Z = 0$).

### Why IPM is Used in This Project
1. **Geometric Rectification**: Parallel lane markings become strictly parallel lines in BEV, eliminating perspective distortion and allowing direct polynomial curve fitting.
2. **Prerequisite for Visual Odometry (VO)**: Frame-to-frame visual odometry on the ground plane requires planar rigid motion (rotation + translation). In perspective imagery, ground motion vectors vary non-linearly with distance from the camera; in a calibrated BEV plane, vehicle forward motion produces uniform linear pixel displacement across the ground image.
3. **Trajectory & Spatial Mapping**: Accurate metric distance estimation and 2D spatial waypoint tracking require an orthographic ground coordinate frame.

---

## 2. Coordinate Frames & Geometric Foundations

The perception subsystem relates three distinct coordinate frames:

```
[Camera 2D Image Plane]        [Robot Ego / World Ground Frame]        [BEV Image Plane]
       (u, v) px                            (X_w, Y_w, Z_w)                 (u', v') px
+-------------------+                    Z_w (Up)                        +-------------------+
| (0,0)         u ->|                     ^                              | (0,0)        u' ->|
|   +---------------+                     |   X_w (Forward)              |   +---------------+
|   |  Perspective  |                     |  /                           |   | Top-Down BEV  |
| v |  Distortion   |                     | /                            | v'| Orthographic  |
| v |  (converging) |                     |/                             | v | (parallel)    |
|   +---------------+                     +------> Y_w (Left)            |   +---------------+
+-------------------+                                                    +-------------------+
```

### 2.1 Coordinate Definitions

1. **Camera Image Frame $(\mathcal{F}_c)$**:
   * Continuous pixel coordinates $(u, v)$ with the origin $(0, 0)$ at the top-left corner of the sensor image.
   * $u \in [0, W_{\text{src}} - 1]$ increases horizontally to the right.
   * $v \in [0, H_{\text{src}} - 1]$ increases vertically downward.
   * Standard camera resolution: $640 \times 480$ pixels (captured from Logitech C615 via V4L2).

2. **Vehicle Ego Ground Frame $(\mathcal{F}_v)$**:
   * 3D Cartesian frame centered at the projection of the rear axle midpoint onto the physical ground plane ($Z_w = 0$).
   * $X_w$ extends forward along the vehicle heading.
   * $Y_w$ extends horizontally to the vehicle's left.
   * $Z_w$ extends vertically upward perpendicular to the road surface.
   * **Fundamental IPM Assumption**: The observed driving surface is a flat, 2D plane defined by $Z_w = 0$.

3. **Bird's-Eye View Frame $(\mathcal{F}_{\text{bev}})$**:
   * 2D orthographic raster coordinates $(u', v')$ with the origin $(0, 0)$ at the top-left corner of the transformed image.
   * $u' \in [0, W_{\text{dst}} - 1]$ (default: 800 pixels).
   * $v' \in [0, H_{\text{dst}} - 1]$ (default: 600 pixels).
   * $v' = 0$ corresponds to the farthest forward lookahead; $v' = H_{\text{dst}} - 1$ corresponds to the ground nearest to the vehicle bumper.

---

## 3. Mathematical Formulation of the Planar Homography

Under the assumption that all features of interest lie on a single planar surface ($Z_w = 0$), the transformation between the camera image plane $\mathbf{p} = [u, v, 1]^T$ and the ground plane BEV image $\mathbf{p}' = [u', v', 1]^T$ is a **projective planar homography** represented by a $3 \times 3$ non-singular matrix $\mathbf{H} \in \mathbb{R}^{3 \times 3}$:

$$\mathbf{p}' \sim \mathbf{H} \, \mathbf{p}$$

$$\begin{bmatrix} x' \\ y' \\ w' \end{bmatrix} = \begin{bmatrix} h_{11} & h_{12} & h_{13} \\ h_{21} & h_{22} & h_{23} \\ h_{31} & h_{32} & h_{33} \end{bmatrix} \begin{bmatrix} u \\ v \\ 1 \end{bmatrix}$$

Converting from homogeneous to Cartesian coordinates:

$$u' = \frac{x'}{w'} = \frac{h_{11}u + h_{12}v + h_{13}}{h_{31}u + h_{32}v + h_{33}}$$

$$v' = \frac{y'}{w'} = \frac{h_{21}u + h_{22}v + h_{23}}{h_{31}u + h_{32}v + h_{33}}$$

### 3.1 Degrees of Freedom & The Four-Point Transform

A $3 \times 3$ homography matrix has 9 entries, but because projective equations are defined up to an arbitrary non-zero scale factor $\lambda \neq 0$, $\mathbf{H}$ has **8 degrees of freedom**.

Each point correspondence $(u_i, v_i) \mapsto (u'_i, v'_i)$ yields 2 independent linear constraints:

$$\begin{aligned}
u'_i (h_{31}u_i + h_{32}v_i + h_{33}) - (h_{11}u_i + h_{12}v_i + h_{13}) &= 0 \\
v'_i (h_{31}u_i + h_{32}v_i + h_{33}) - (h_{21}u_i + h_{22}v_i + h_{23}) &= 0
\end{aligned}$$

Consequently, exactly **four non-collinear point correspondences** are necessary and sufficient to uniquely solve for $\mathbf{H}$ (up to scale).

In `perception/create_ipm_calibration.py`, this is solved using OpenCV's `cv2.getPerspectiveTransform(src_points, dst_points)`.

```
Source Quadrilateral (Image Space)        Destination Rectangle (BEV Space)
(Selected Ground Region)                  (Orthographic Canvas)

TL (x1, y1) -------- TR (x2, y2)          (0,0) ---------------- (W-1, 0)
    \                  /                    |                        |
     \                /                     |                        |
      \              /                      |                        |
       \            /                       |                        |
  BL (x4, y4) ----- BR (x3, y3)            (0, H-1) ----------- (W-1, H-1)
```

---

## 4. Source Quadrilateral Validation & Safety Constraints

The calibration generator enforces rigorous mathematical guards on the input source points before computing the homography:

### 4.1 Strict Point Ordering Contract
The four input points must be supplied in exact clockwise/anti-clockwise sequence:
1. **Top-Left (TL)**: Far-left ground boundary point.
2. **Top-Right (TR)**: Far-right ground boundary point.
3. **Bottom-Right (BR)**: Near-right ground boundary point.
4. **Bottom-Left (BL)**: Near-left ground boundary point.

### 4.2 Geometric Convexity & Degeneracy Verification
A random, self-intersecting (bow-tie), or collinear set of four points will produce an invalid transformation that folds the image over itself or causes coordinate singularity.

In `validate_quadrilateral()` (`perception/create_ipm_calibration.py`):
1. **Image Boundary Enforcement**:
   $$\forall i \in \{1,2,3,4\}: \quad 0 \le x_i < W_{\text{src}} \quad \text{and} \quad 0 \le y_i < H_{\text{src}}$$
2. **Convexity Check**:
   $$\text{cv2.isContourConvex}(\text{contour}) == \text{True}$$
   Ensures that internal angles are strictly less than $180^\circ$ and that the quadrilateral does not self-intersect.
3. **Minimum Area Threshold**:
   $$\text{Area}(\text{contour}) = \frac{1}{2} \left| \sum_{i=1}^{4} (x_i y_{i+1} - x_{i+1} y_i) \right| \ge 100 \text{ px}^2$$
   Prevents degenerate point sets that collapse to a line or point.
4. **Homography Invertibility**:
   $$|\det(\mathbf{H})| \ge 10^{-12}$$
   Ensures that $\mathbf{H}$ is non-singular and invertible.

---

## 5. Backward Mapping & Bilinear Interpolation Runtime

In `perception/ipm_headless.py`, transformation is performed via:

```python
bev = cv2.warpPerspective(
    frame,
    self.H,
    (self.dst_w, self.dst_h),
    flags=cv2.INTER_LINEAR,
    borderMode=cv2.BORDER_CONSTANT,
    borderValue=(0, 0, 0)
)
```

### 5.1 Backward Warping Mechanism
Forward mapping (calculating $(u', v')$ for each $(u, v)$ in the source image) leads to rounding holes (unmapped destination pixels) and aliasing artifacts.

OpenCV executes **backward mapping (inverse warping)**:
1. For every integer pixel location $(u', v')$ on the destination grid:
   $$\mathbf{p} \sim \mathbf{H}^{-1} \mathbf{p}'$$
2. The computed source coordinate $(u, v)$ is generally non-integer (real-valued).
3. **Bilinear Interpolation (`cv2.INTER_LINEAR`)** samples the four surrounding pixel neighbors $( \lfloor u \rfloor, \lfloor v \rfloor )$ to produce a continuous, antialiased intensity value.
4. Pixels whose back-projected coordinates lie outside $[0, W_{\text{src}}-1] \times [0, H_{\text{src}}-1]$ are assigned black pixels (`borderMode=cv2.BORDER_CONSTANT`, value $0$).

---

## 6. Calibration JSON Specification & Contract

The calibration file (`calibration/ipm_calibration.json`) forms the contract between calibration generation and runtime transformation.

### 6.1 Schema Specification

```json
{
    "source_image_width": 640,
    "source_image_height": 480,
    "source_points_px": [
        [100.0, 80.0],
        [540.0, 80.0],
        [540.0, 430.0],
        [100.0, 430.0]
    ],
    "destination_width_px": 800,
    "destination_height_px": 600,
    "homography": [
        [1.8181818181818181, 0.0, -181.8181818181818],
        [0.0, 1.7114285714285714, -136.9142857142857],
        [0.0, 0.0, 1.0]
    ],
    "point_order": [
        "top_left",
        "top_right",
        "bottom_right",
        "bottom_left"
    ],
    "physical_scale": null,
    "status": "pixel-calibrated; physical scale not established"
}
```

### 6.2 Field Dictionary

| Field | Type | Description | Strict Contract / Constraints |
| :--- | :--- | :--- | :--- |
| `source_image_width` | `int` | Expected input frame width in pixels | Must exactly match camera frame width ($640$) |
| `source_image_height` | `int` | Expected input frame height in pixels | Must exactly match camera frame height ($480$) |
| `source_points_px` | `list[list[float]]` | 4 coordinates $[[x_1, y_1], [x_2, y_2], [x_3, y_3], [x_4, y_4]]$ | Must be ordered TL, TR, BR, BL |
| `destination_width_px` | `int` | Output BEV raster width in pixels | Typically $800$ (must be $\ge 2$) |
| `destination_height_px`| `int` | Output BEV raster height in pixels | Typically $600$ (must be $\ge 2$) |
| `homography` | `list[list[float]]` | $3 \times 3$ projective matrix entries | Must be finite with $|\det(\mathbf{H})| \ge 10^{-12}$ |
| `point_order` | `list[str]` | Human-readable verification labels | `["top_left", "top_right", "bottom_right", "bottom_left"]` |
| `physical_scale` | `null` or `dict` | Metric scale factors ($s_x, s_y$ in meters/pixel) | **`null` in v0.2.0**; metric calibration is unestablished |
| `status` | `str` | Subsystem lifecycle state string | Explicitly denotes calibration readiness |

### 6.3 Input Resolution Guard
In `IPMTransformer.transform(frame)`:
```python
if (width, height) != (self.src_w, self.src_h):
    raise ValueError(
        f"Frame is {width}x{height}, but calibration expects "
        f"{self.src_w}x{self.src_h}. Recalibrate or change camera resolution."
    )
```
If a user attempts to apply a $1920 \times 1080$ calibration file to a $640 \times 480$ live camera stream, execution halts immediately with a clear diagnostic instead of silently producing corrupted or out-of-bounds output.

---

## 7. Metric vs. Pixel Calibration

A critical distinction must be maintained during development:

| Property | Current State (v0.2.0) | Target State (v0.3.0+) |
| :--- | :--- | :--- |
| **Calibration Type** | **Pixel-to-Pixel Homography** | **Metric Ground Homography** |
| **Output Units** | Raster Pixels $(u', v')$ | Physical Meters $(X_w, Y_w)$ |
| **Aspect Ratio** | Arbitrary rectangular stretch ($800 \times 600$) | Metric isotropic ($1\text{ pixel} = k\text{ millimeters}$) |
| **Distance Measurement** | Cannot calculate physical meters | Direct Euclidean distance: $d = \sqrt{\Delta X^2 + \Delta Y^2}$ |
| **Visual Odometry** | Uncalibrated pixel drift only | Absolute metric velocity ($\text{m/s}$) |

> [!WARNING]
> **Do not use the current BEV output to estimate physical distances or speeds.**  
> The destination canvas ($800 \times 600$) was selected to maximize image resolution across the transformed region. Until a physical calibration grid with known centimeter spacing (e.g. four tape markers placed exactly $1.0\text{ m}$ apart longitudinally and $0.5\text{ m}$ apart laterally) is captured, physical scale remains explicitly unestablished (`physical_scale: null`).

---

## 8. Physical Dependencies & Vehicle Mounting Sensitivity

Planar Inverse Perspective Mapping assumes a static rigid-body extrinsic matrix between the camera and the ground plane:

$$\mathbf{T}_{c}^{w} = \begin{bmatrix} \mathbf{R}_{c}^{w} & \mathbf{t}_{c}^{w} \\ \mathbf{0}_{1 \times 3} & 1 \end{bmatrix}$$

Because the homography embeds camera pitch ($\theta$), camera roll ($\phi$), and camera height ($h$):

1. **Mounting Rigidity**: The camera mount on the 1:10 chassis must be rigidly bolted. A pitch change of only $1.5^\circ$ shifts the reprojected ground lookahead boundary by over $15\text{ cm}$ at distance.
2. **Chassis Pitch/Squat Dynamics**:
   * Sudden acceleration causes chassis rear squat (pitching the camera upward). In BEV, this causes ground lines to artificially expand forward.
   * Hard braking causes chassis front dive (pitching downward), compressing the apparent ground plane.
   * In future phases (v0.4.0), dynamic pitch compensation using pitch estimates from the ICM-20948 IMU can rectify the homography in real time.
3. **Non-Planar Obstacles**: Objects protruding above the ground plane (such as walls, equipment, vertical posts, or other vehicles) violate the $Z=0$ assumption. In the BEV image, vertical objects appear as distorted radial smears radiating outward from the camera optical center. This is expected optical behavior, not a software bug.

---

## 9. Automated Regression Testing Methodology

The test suite in `perception/test_ipm.py` provides deterministic regression coverage for the core transformation library:

| Test Case Name | Target Mechanism | Validation Criterion |
| :--- | :--- | :--- |
| `test_valid_transformation_dimensions` | `IPMTransformer.transform()` | Input $640 \times 480 \to$ output exactly matches $(600, 800, 3)$. |
| `test_rejects_wrong_input_resolution` | Resolution Guard | Input $1280 \times 720$ against $640 \times 480$ calibration raises `ValueError`. |
| `test_rejects_malformed_homography` | Schema Guard | $2 \times 2$ homography matrix raises `ValueError`. |
| `test_rejects_singular_homography` | Invertibility Guard | Matrix with zero determinant ($|\det| < 10^{-12}$) raises `ValueError`. |
| `test_generator_rejects_invalid_quadrilateral` | `validate_quadrilateral()` | Self-intersecting / bow-tie points fail `isContourConvex` and exit with non-zero return code. |

Execute the suite directly via:
```bash
python3 /home/pi/robo/perception/test_ipm.py
```

---

## 10. Performance Profile on Raspberry Pi 5

Benchmarking executed on the production hardware (Raspberry Pi 5, 2.4 GHz Broadcom BCM2712, 4-core Cortex-A76):

* **Resolution**: $640 \times 480$ V4L2 raw input $\to 800 \times 600$ 3-channel BEV output.
* **Duration**: 200 consecutive frames processed.
* **Elapsed Wall Time**: $13.60\text{ seconds}$.
* **Measured Processing Throughput**: **$14.70\text{ FPS}$** (average).
* **Snapshot Overhead**: Negligible ($4$ periodic JPEG writes).

> [!NOTE]
> The command-line argument `--fps 20` supplied to `ipm_headless.py` sets the playback frame rate parameter of the output `cv2.VideoWriter`. It **does not force or guarantee** 20 FPS processing throughput. The measured throughput of $14.70\text{ FPS}$ is governed by camera V4L2 USB transfer latency, memory copying, and single-threaded CPU bilinear perspective warping.

### Optimization Strategies for v0.3.0+
1. **Downsampled BEV Grid**: Reducing output canvas from $800 \times 600$ to $400 \times 300$ cuts interpolation pixel count by $75\%$, increasing warp throughput to $> 40\text{ FPS}$.
2. **Precomputed Remap Lookup Tables**:
   `cv2.initUndistortRectifyMap()` or precomputing `(map_x, map_y)` grid coordinates converts `cv2.warpPerspective()` into an optimized `cv2.remap()` operation, leveraging NEON SIMD instructions on the Cortex-A76.
3. **Region Cropping**: Processing only the road surface region of interest rather than the entire frame prior to warping.


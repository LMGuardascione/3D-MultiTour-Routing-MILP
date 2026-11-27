
Markdown
## Authors

* **Luigi Maria Guardascione** — [@LMGuardascione](https://github.com/LMGuardascione)
* **Giada Gaudioso** — [@giada927](https://github.com/giada927)

# 3D Multi-Tour Inspection Routing & Base Location Optimization (MILP)

A Mixed-Integer Linear Programming (MILP) model in Python (`python-mip`) for solving 3D multi-tour UAV/robot inspection routing with joint charging/launch base selection and per-tour battery energy constraints.

## Problem Overview

Given a 3D point cloud of inspection targets (`x, y, z`) representing building facades/structures, the pipeline automatically infers the deployment zone and solves the joint location-routing problem:
1. **Automatic Graph & Candidate Base Generation:**
   - Computes the front entry/attack node threshold ($y \le y_{\text{constr}}$) and generates a discrete 2D grid of candidate base locations at ground level ($z = 0$) directly from the point cloud bounding box.
   - Connects inspection nodes satisfying spatial proximity and axis-alignment rules (`distance <= 4` or `distance <= 11` with at least two coordinate deltas `<= 0.5`).
   - Connects candidate bases to designated entry/attack nodes.
2. **Asymmetric 3D Kinematics & Energy:**
   - **Travel Time:** $t_{ij} = \max\left(\frac{\sqrt{\Delta x^2 + \Delta y^2}}{v_{\text{horiz}}}, \frac{|\Delta z|}{v_{\text{vert}}}\right)$ with $v_{\text{horiz}} = 1.5\text{ m/s}$, $v_{\text{up}} = 1\text{ m/s}$, $v_{\text{down}} = 2\text{ m/s}$.
   - **Energy Cost:** $e_{ij} = 10\sqrt{\Delta x^2 + \Delta y^2} + c_{\text{vert}}|\Delta z|$ with $c_{\text{up}} = 50\text{ J/m}$ and $c_{\text{down}} = 5\text{ J/m}$.
3. **Joint MILP Optimization (`Find_solution_multitour`):**
   - Selects a single optimal base location $b^* \in B$.
   - Plans up to $K = \max(1, \lfloor (N-1)/8 \rfloor)$ energy-constrained tours covering all inspection nodes while minimizing total mission duration.

## Mathematical Formulation

### Sets & Parameters
* $V$: Set of all nodes ($|V| = N$), partitioned into candidate bases $B$ and target nodes $V \setminus B$.
* $E$: Set of directed feasible edges $(i, j)$.
* $K = \{0, \dots, K_{\max}-1\}$: Set of candidate tours.
* $t_{ij}, e_{ij}$: Travel time $[\text{s}]$ and energy cost $[\text{J}]$ of edge $(i, j) \in E$.
* $E_{\text{bat}}$: Battery energy capacity per tour $[\text{J}]$ ($1\text{ W}\cdot\text{h} = 3600\text{ J}$).
* $U = 2|E|$: Flow coupling upper bound.

### Decision Variables
* $x_{ijk} \in \{0, 1\}$: $1$ if edge $(i,j)$ is traversed during trip $k$, $0$ otherwise.
* $b_u \in \{0, 1\}$: $1$ if candidate node $u \in B$ is chosen as the base, $0$ otherwise.
* $z_k \in \{0, 1\}$: $1$ if trip $k$ is active, $0$ otherwise.
* $f_{ijk} \in \{0, \dots, N-1\}$: Integer flow variable on edge $(i,j)$ during trip $k$.

### Objective Function & Constraints

$$\min \sum_{k \in K} \sum_{(i,j) \in E} t_{ij} x_{ijk}$$

Subject to:

1. **Single Base Selection:**
   $$\sum_{u \in B} b_u = 1$$

2. **Base-Edge Activation Coupling:**
   $$x_{ijk} \le b_u \quad \forall k \in K, \forall u \in B, \forall (i,j) \in E : i = u \lor j = u$$

3. **Single Departure & Return per Active Trip:**
   $$\sum_{u \in B} \sum_{(u,j) \in E} x_{ujk} \le z_k, \quad \sum_{u \in B} \sum_{(j,u) \in E} x_{juk} \le z_k \quad \forall k \in K$$

4. **Complete Target Coverage:**
   $$\sum_{k \in K} \sum_{(i,j) \in E} x_{ijk} \ge 1 \quad \forall i \in V \setminus B$$

5. **Edge-to-Trip Activation:**
   $$x_{ijk} \le z_k \quad \forall k \in K, \forall (i,j) \in E$$

6. **Degree Flow Conservation:**
   $$\sum_{(i,j) \in E} x_{ijk} = \sum_{(j,i) \in E} x_{jik} \quad \forall k \in K, \forall i \in V \setminus B$$

7. **Per-Tour Battery Energy Budget:**
   $$\sum_{(i,j) \in E} e_{ij} x_{ijk} \le E_{\text{bat}} \quad \forall k \in K$$

8. **Commodity Flow Balance (Connectivity & Subtour Elimination):**
   $$\sum_{(i,j) \in E} f_{ijk} + \sum_{(i,j) \in E} x_{ijk} = \sum_{(j,l) \in E} f_{jlk} \quad \forall k \in K, \forall j \in V \setminus B$$

9. **Flow-Edge Capacity Coupling:**
   $$f_{ijk} \le U \cdot x_{ijk} \quad \forall (i,j) \in E, \forall k \in K$$

## Results

### Combined 3D Trajectory & Base Selection
![Combined 3D Tours](tour_combined.png)

### Individual Tour Breakdown
![Individual 3D Tours Grid](Figure_consistences_of_trip.png)


## Installation & Usage

Install dependencies (uses the built-in open-source `CBC` solver):

```bash
pip install -r requirements.txt
```

Run the optimizer by passing the target CSV file (default solver time limit: `200.0 s`):

```bash
python main.py nodes.csv
```

Or specify a custom solver timeout ($\text{s}$):

```bash
python main.py nodes.csv --time 300
```

When prompted in the terminal, enter the desired per-tour battery capacity in $\text{W}\cdot\text{h}$ (e.g., `1` for nodes.csv for instance).

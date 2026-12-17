// mesh_bem manual. Build:  python3 -c "import typst; typst.compile('manual.typ', output='manual.pdf')"
//                  or:  typst compile manual.typ
#set document(title: "mesh_bem — boundary elements in mesh_tools", author: "mesh_bem authors")
#set page(paper: "a4", margin: (x: 2.2cm, y: 2.4cm), numbering: "1")
#set text(font: ("New Computer Modern", "Libertinus Serif"), size: 10.5pt, lang: "en")
#set heading(numbering: "1.1")
#set math.equation(numbering: "(1)")
#set par(justify: true)
#show link: set text(fill: rgb("#1f4e8c"))
#show raw.where(block: true): set block(fill: luma(245), inset: 8pt, radius: 3pt, width: 100%)

#let div = math.op("div")
#let curl = math.op("curl")
#let grad = math.op("grad")
#let n = $bold(n)$
#let note(body) = block(fill: rgb("#eef4fb"), inset: 8pt, radius: 3pt, width: 100%, body)

#align(center)[
  #text(22pt, weight: "bold")[mesh_bem]
  #v(-0.4em)
  #text(13pt)[Boundary elements in mesh_tools — manual]
  #v(0.2em)
  #text(10pt)[Mathematical foundations, numerics, eddy currents, software design]
]

#outline(depth: 2)
#pagebreak()

= Introduction

mesh_bem is a C++23 library for boundary element methods (BEM). Its first application is the
simulation of *eddy currents in the frequency domain* with pure boundary element methods: only the
surfaces of the conductors are meshed, the air is represented exactly by integral operators. The
library handles

- 2D problems (curves in the plane; currents along $z$) and 3D problems (triangle and quadrilateral
  surface meshes, also mixed),
- several subdomains with different materials,
- conductors with holes (rings), which need cohomology,
- dense matrices for small problems and hierarchical matrices with adaptive cross approximation
  (ACA) for large ones,
- OpenMP parallel assembly and matrix-vector products.

It is accompanied by a command line tool, a Python module, unit
tests against analytic solutions and example programs of increasing difficulty.

== How to read this manual

@sec-bie recalls the boundary integral operators from Green's identities; @sec-discrete explains
how they are discretised, including the singular integrals; @sec-fast the H-matrix compression;
@sec-transmission the multi-domain single-trace formulation; @sec-eddy2d and @sec-eddy3d the eddy
current models. @sec-software describes the code. The derivations keep the signs and conventions
of the code, so formulas can be compared line by line with the sources named in the margin notes.

Good introductions for a master student: Steinbach @steinbach (the operators and their
analysis, very readable), Sauter & Schwab @sauterschwab (discretisation and quadrature),
Rjasanow & Steinbach @rjasanow (fast methods, ACA), Bebendorf @bebendorf (H-matrices),
Gibson @gibson (BEM for electromagnetics, engineering view), Bossavit @bossavit (eddy currents,
topology), Gross & Kotiuga @grosskotiuga (cohomology in computational electromagnetics).

= Boundary integral operators <sec-bie>

== Green's representation formula

Let $Omega subset RR^d$ ($d = 2, 3$) be a bounded domain with boundary $Gamma$ and outward unit
normal $n$. For $u$ solving
$ -Delta u - k^2 u = 0 quad "in" Omega $ <eq-helmholtz>
Green's second identity with the fundamental solution $G$ (solution of $-Delta G - k^2 G = delta$)
gives for $x in Omega$
$ u(x) = integral_Gamma G(x, y) partial_n u(y) dif s_y - integral_Gamma partial_(n_y) G(x, y) u(y) dif s_y . $ <eq-repr>
The functions $G$ used in mesh_bem (`kernel/kernels.hpp`):

#table(
  columns: 3, stroke: 0.4pt, inset: 5pt,
  [*kernel*], [*$G(r)$, $r = |x-y|$*], [*use*],
  [Laplace 3D], [$1 / (4 pi r)$], [electro-/magnetostatics, potential flow],
  [Helmholtz 3D], [$e^(i k r) / (4 pi r)$], [acoustics, eddy currents ($k^2 = -i omega mu sigma$)],
  [Laplace 2D], [$-1/(2 pi) log r$], [2D statics, air in 2D eddy problems],
  [Helmholtz 2D], [$i/4 H_0^((1))(k r) = 1/(2 pi) K_0(-i k r)$], [2D eddy currents, 2D waves],
)

For eddy currents $k^2 = -i omega mu sigma$ is imaginary; mesh_bem takes the root with $Im k >= 0$, so
$e^(i k r)$ decays like $e^(-r slash delta)$ with the skin depth $delta = sqrt(2 slash (omega mu sigma))$.
The modified Bessel functions $K_0, K_1$ of complex argument are computed by series for $|z| <= 2$
and Steed's continued fraction otherwise (`kernel/bessel.cpp`, checked against SciPy to $10^(-12)$).

== Traces, layer potentials, jump relations

With the Dirichlet trace $gamma_0 u = u|_Gamma$ and the Neumann trace $gamma_1 u = partial_n u$
we write @eq-repr as $u = cal(S)(gamma_1 u) - cal(D)(gamma_0 u)$ with the single and double layer
potentials
$ (cal(S) t)(x) = integral_Gamma G(x,y) t(y) dif s_y, quad (cal(D) v)(x) = integral_Gamma partial_(n_y) G(x,y) v(y) dif s_y . $
Taking traces from inside ($x -> Gamma$) gives the four boundary integral operators
$ V = gamma_0 cal(S), quad K = gamma_0 cal(D) + 1/2, quad K' = gamma_1 cal(S) - 1/2, quad W = -gamma_1 cal(D) $
(on smooth parts of $Gamma$; $K$, $K'$ are principal values). For the Laplace operator on the
unit sphere they diagonalise on spherical harmonics $Y_l$ @steinbach:
$ V Y_l = 1/(2l+1) Y_l, quad K Y_l = K' Y_l = -1/(2(2l+1)) Y_l, quad W Y_l = (l(l+1))/(2l+1) Y_l $
— the first operator test of mesh_bem (`src/test/test_operators.cpp`).

== Calderón identities

The traces of a solution satisfy the *interior Calderón identities*
$ mat(gamma_0 u; gamma_1 u) = underbrace(mat(1/2 - K, V; W, 1/2 + K'), cal(C)_"int") mat(gamma_0 u; gamma_1 u), $ <eq-calderon>
and for an exterior domain (solutions decaying at infinity, $n$ still pointing out of $Omega$)
$cal(C)_"ext" = I - cal(C)_"int"$. Every BEM formulation in mesh_bem is a choice of rows of such
identities, glued together with interface conditions.

== Hypersingular operator by integration by parts

$W$ is a finite part integral. For continuous piecewise polynomial functions Nédélec's formula
@nedelec turns its bilinear form into a weakly singular one:
$ chevron.l W u, v chevron.r = integral_Gamma integral_Gamma G(x,y) [ curl_Gamma u(y) dot curl_Gamma v(x) - k^2 (n_x dot n_y) u(y) v(x) ] dif s_y dif s_x $ <eq-nedelec>
with the surface curl $curl_Gamma u = nabla_Gamma u times n$ (2D: the tangential derivative $d u slash d s$).

= Discretisation <sec-discrete>

== Galerkin method and function spaces

A boundary integral equation $A u = f$ is solved in a finite dimensional space $X_h = "span"{phi_j}$
and tested with the same (or a dual) space:
$ sum_j chevron.l A phi_j, psi_i chevron.r u_j = chevron.l f, psi_i chevron.r . $
The matrix entries are double integrals over pairs of cells. Spaces (`space/space.hpp`):

- *P0*: piecewise constants (one value per cell) — Neumann data, charge densities.
- *P1*: continuous, piecewise linear (triangles, segments) or bilinear (quadrilaterals) — Dirichlet data, potentials.
- *RWG / RT0*: div-conforming vector fields, one degree of freedom per edge @rwg. mesh_bem normalises
  them by *flux*: the degree of freedom is the total flux through the edge (no edge length factor),
  so the divergence is $plus.minus 1 slash |T|$ on each cell. On the reference triangle with local
  edge $e$ opposite vertex $p$ the shape function is $hat(phi)_e (xi) = xi - hat(p)$; it is mapped
  with the contravariant Piola transform $phi = 1/J (hat(phi)_1 t_1 + hat(phi)_2 t_2)$, $J = |t_1 times t_2|$.

The global sign of an RWG function is fixed by the edge orientation (lower to higher node number):
positive flux goes from the cell traversing the edge in that direction to the other cell. With this
choice the *surface curl of a P1 hat function is exactly the edge-node incidence*:
$ curl_Gamma phi_v = sum_e D_0[e, v] bold(f)_e, quad D_0[e, v] = cases(+1 & "if" v "is the end node of" e, -1 & "if" v "is its start node", 0 & "otherwise") $ <eq-discrete-curl>
which the 3D eddy current solver uses to couple scalar potentials and surface currents without
quadrature (@sec-eddy3d).

== Reference cells and geometry

Cells are mapped from reference cells: segment $[0,1]$, triangle ${xi_1, xi_2 >= 0, xi_1 + xi_2 <= 1}$,
square $[0,1]^2$ (cyclic vertex order, bilinear map). `geometry/cell.hpp` evaluates the point, the
tangents $t_i = partial x slash partial xi_i$, the normal, the surface element $J$ and the
contravariant basis $g^i$ (so $nabla_Gamma u = sum_i partial_i hat(u) g^i$).

== Regular quadrature

Separated cells (no common vertex) use tensor products of Gauss rules: symmetric triangle rules
up to degree 5 (Dunavant @dunavant style), collapsed Gauss rules above, Gauss tensor rules on
squares. The number of points grows when the cells get close (`QuadOptions`: far / mid / near
by the ratio of centre distance to cell diameter).

== Singular quadrature: Sauter–Schwab

For touching cells the integrand is singular where $x = y$. Sauter and Schwab @sauterschwab
(Sect. 5.2) split the pair of reference triangles $hat(T) times hat(T)$ into simplices and map
each to $[0,1]^4$ with a Duffy-type transformation whose Jacobian contains the factor that cancels
the $1/r$ (or $1/r^2$) singularity; afterwards a tensor Gauss rule converges exponentially.
For the reference triangle ${0 <= eta <= xi <= 1}$ the vertex-adjacent case reads
$ integral_(hat(T)) integral_(hat(T)) k(hat(x), hat(y)) = integral_([0,1]^4) xi^3 eta_2 sum_(j=1)^2 k(hat(x)_j, hat(y)_j), quad
  hat(x)_1 = (xi, xi eta_1), hat(y)_1 = (xi eta_2, xi eta_2 eta_3), $
with the roles exchanged for $j = 2$; the edge (5 terms) and coincident (6 terms) cases are in
`quadrature/rules.cpp`. The tests verify the maps by integrating polynomials exactly and the
convergence on $1/|x - y|$.

*Mixed cell types.* A quadrilateral is split into two reference triangles along its 0–2 diagonal.
For a pair of touching cells every pair of sub-triangles is classified by the global node numbers of
its corners (coincident, common edge, common vertex or none), the corners are renumbered so the
shared ones come first, and the triangle rule is used with the sub-triangle mapped into the
reference cell (`assembly/pair_integrator.hpp`). The cell maps themselves stay bilinear, so the
singularity is still regularised. This is how triangle/quad pairs are integrated without separate
formulas — and why the pair integrator is a template on the *pair* of cell types.

*2D.* For segments the singularity is logarithmic; after a Duffy split at the singular point a
Gauss rule geometrically graded towards it ($h p$-quadrature) gives exponential convergence.

= Fast methods <sec-fast>

== Hierarchical matrices

For $N$ unknowns the dense matrix costs $N^2$ memory and time. The kernel $G(x, y)$ is smooth
when $x$ and $y$ are far apart *compared to the size of the regions they come from*. A cluster tree
splits the degrees of freedom recursively along the longest side of their bounding box; a block
$t times s$ of clusters is *admissible* if
$ min("diam" t, "diam" s) <= eta "dist"(t, s) . $
Admissible blocks are stored as $U V^T$ with small rank, the rest densely
(`hmatrix/hmatrix.cpp`). Storage and matrix-vector products cost $O(N log N)$ @bebendorf @hackbusch.

== Adaptive cross approximation

ACA @bebendorf @rjasanow builds $U V^T$ from single rows and columns: pick a row $i^*$, take the
residual row, its largest entry gives the column $j^*$, the residual column gives the next
$u$, its largest entry the next row, and so on, until $||u_k|| ||v_k|| <= epsilon ||S_k||_F$ with the
Frobenius norm of the approximation updated incrementally. A QR factorisation of $U$ and $V$ and an
SVD of $R_U R_V^T$ then truncate the rank to the accuracy $epsilon$ (recompression).

*Which accuracy?* A tolerance relative to each block ($||A_b - U V^T|| <= epsilon ||A_b||$) is the
textbook choice, but it wastes rank: for the strongly damped eddy current kernel
$e^(-"Im" k r) slash r$ far blocks are tiny, and approximating them to $10^(-6)$ of *their own*
size costs ranks of 20 and more for entries that are irrelevant for the matrix-vector product.
mesh_bem therefore asks for an error relative to the *whole* matrix: with the root mean square
$a_"rms"$ of the near-field entries, block $b$ of size $m times n$ gets the absolute tolerance
$ ||A_b - U V^T||_F <= epsilon a_"rms" sqrt(m n) , $
used as stopping criterion of ACA and as threshold of the singular values in the recompression
(which may return rank 0). The global relative error is then still $O(epsilon)$
(`HMatrixOptions::global_tolerance`). Blocks whose kernel has decayed below
$epsilon slash 100$ over the cluster distance ($"Im" k dot "dist" > log(100 slash epsilon)$, the
`decay_rate()` of the evaluator) are not computed at all. On the 3D eddy current problem with
10 000 unknowns this reduced the EFIE assembly from 43 s to 16 s and its memory from 420 to 120 MB at
unchanged accuracy. With ranks this small a generous admissibility $eta = 3$ and entry-wise ACA
already for blocks from 32 rows on pay off (smaller near field).

*Transposed application.* $A^T$ of an H-matrix needs no second assembly: low-rank blocks
apply $V (U^T x)$, dense blocks $D^T x$. The adjoint double layer $K'$ is the transpose of $K$
in the Galerkin sense ($chevron.l K' t, v chevron.r = chevron.l t, K v chevron.r$), so the solvers
apply the H-matrix of $K$ transposed instead of assembling $K'$.

*Hypersingular operator through the single layer.* @eq-nedelec with $k = 0$ and piecewise linear
$u, v$ on flat triangles has constant surface curls per cell, so
$ W = sum_(d=1)^3 C_d^T V_0 C_d , quad (C_d)_(tau i) = (curl_Gamma phi_i)_d |_tau , $
with the single layer $V_0$ of piecewise constants. In the H-matrix path the 3D eddy current
solver uses this form: the near field of $V_0$ is exactly the set of close cell pairs (clusters of
P1 nodes drag in a halo of neighbouring cells) and each pair needs one integral instead of nine,
a factor 4 in assembly time.

== Assembly without redundancy

A matrix entry of a P1 or RWG function couples all cells around a node or an edge, so
computing blocks entry by entry integrates the same pair of cells many times. mesh_bem therefore
assembles an H-matrix in three steps: (1) classify the blocks; (2) integrate *every pair of
cells* that touches a dense block exactly once, in parallel, and scatter its local matrix into
all dense blocks it contributes to; (3) compress small admissible blocks from these dense
entries and run entry-wise ACA only on large blocks, where it is cheaper than a dense
evaluation. Far-field quadrature data (points, weights, basis values) is cached per cell.

== Iterative solution and preconditioning

Systems assembled as H-matrices are solved with restarted GMRES @saad (`linalg/gmres.cpp`).
Boundary integral operators of the first kind are badly conditioned (the condition number grows
like $h^(-1)$), and the block systems mix operators of different order. The *near field* —
the dense blocks of the H-matrices, sparse coupling terms exactly — captures the local part of
the operator, which dominates the bad conditioning. Every operator in mesh_bem can report its near
field, also through sums, products, block systems and embeddings, so the near field of the
whole system is available as a sparse matrix; its incomplete LU factorisation (ILUT, Eigen) is
the right preconditioner of GMRES. On a two-domain Helmholtz transmission problem this cuts the
iterations from 160 to 14–18.
Only the inadmissible blocks count as near field (admissible blocks stored densely because they
did not compress are far field). BEM entries decay only like $1 slash r$, so most near-field
entries are small but dominate the cost of the factorisation: entries with
$|a_(i j)| < delta sqrt(|a_(i i)| |a_(j j)|)$, $delta = 10^(-3)$ (`SolverOptions::preconditioner_drop`),
are dropped before the ILU. On the eddy current problem this keeps 14 % of the entries, cuts the
set-up from 6.7 s to 0.8 s and the peak memory from 2.7 to 0.9 GB, with the same GMRES iterations.
Operators compose functionally (`linalg/linear_operator.hpp`): block systems, sums, products,
embeddings of sub-spaces — and, for the dense path, the same expression is densified structurally
(products by GEMM) for LU factorisation with Eigen.

= Transmission problems on several domains <sec-transmission>

== The single-trace formulation

Let domains $D_k$ carry coefficients $alpha_k$ and wave numbers $k_k$:
$ -div(alpha_k nabla u) - alpha_k k_k^2 u = 0 "in" D_k, quad [u] = 0, quad [alpha partial_n u] = 0 "on interfaces" . $
Unknowns are the traces on the skeleton (all cells): $u in "P1"$ and $lambda = alpha partial_n u in "P0"$,
with $n$ the mesh normal of each cell. Seen from $D_k$ with its outward normal, the Cauchy data are
$c_k = (u, S_k lambda)$ where $S_k = plus.minus 1$ per cell. Each domain gives an interior
Calderón identity $A_k c_k = 1/2 c_k$ with the scaled operator
$ A_k = mat(-K_k, V_k slash alpha_k; alpha_k W_k, K'_k) . $
Testing the *first* row with Neumann test functions and the *second* row with Dirichlet test
functions, the identity terms of the two domains at an interface cancel because $S_k$ has opposite
signs there @vonpetersdorff @claeys. The result is
$ mat(sum_k alpha_k W_k, sum_k K_k^T S_k; -sum_k S_k K_k, sum_k S_k V_k S_k slash alpha_k) mat(u; lambda) = mat(f_v; f_mu) $
(driver `drivers/transmission_stf` in C++, `mesh_bem.drivers.transmission_stf` in Python: per domain
the block of $A_k$ is assembled on the domain's own boundary and embedded into the skeleton by the
signed maps of `domain_traces`, $E_k = "diag"(P_1, P_0 S_k)$). An incident field $u_"inc"$ in the domain of its sources contributes
$f = -chevron.l chevron.l c(u_"inc"), dot chevron.r chevron.r$, because it is "exterior" to that domain:
$cal(C) c(u_"inc") = 0$.

== Floating constants

A domain may carry an unknown constant: $u = c_k + w$ with $w$ solving the homogeneous equation.
The column of $c_k$ is $-(A_k - 1/2)(1, 0)$ and a linear constraint on the flux closes the system.
The 2D eddy current driver uses it for the applied voltage of each conductor.

== Validation

Permeable sphere in a uniform field (`src/test/test_transmission.cpp`, example 3): the field inside is
$3/(mu_r + 2) H_0$; mesh_bem reproduces it to $3 dot 10^(-6)$ with 1922 unknowns. Transparent interfaces
(the same material on both sides, three domains, Helmholtz with complex $k$, triangles and quads):
the scattered field vanishes and the trace error converges like $O(h^2)$.

= Eddy currents in 2D <sec-eddy2d>

== Model

Currents flow along $z$; the magnetic vector potential is $A = A_z (x, y)$, $B = curl(A e_z)$, time
factor $e^(i omega t)$. With the applied voltage per metre $V_k$ of conductor $k$,
$ -1/mu_k Delta A + i omega sigma_k A = sigma_k V_k "in conductor" k, quad Delta A = 0 "in air", $
with $A$ and $1/mu partial_n A$ continuous. The substitution $w = A - V_k slash (i omega)$ makes the
conductor equation homogeneous Helmholtz with $k^2 = -i omega mu_k sigma_k$, i.e. the kernel
$K_0(sqrt(i omega mu sigma) r) slash 2 pi$. The total current is
$ I_k = integral_(D_k) sigma_k (V_k - i omega A) dif a = -integral_(partial D_k) 1/mu_k partial_n A dif s $
(Ampère), which is the constraint of the floating constant $V_k slash (i omega)$. Holes are bounded air
domains; nothing else is needed in 2D.

The impedance per metre is $Z = V slash I$; the losses follow from the Poynting flux through the
boundary, $P = -1/2 Re integral_(partial D) E_z overline(1/mu partial_n A) dif s$ with
$E_z = -i omega (A - V slash (i omega))$ — again boundary data only.

*Fields at points.* $A$ follows from the representation formula of each domain,
$A = cal(S)(partial_n A) - cal(D)(A) + "const"$, and $B = (partial_y A, -partial_x A)$ from its
exact gradient. With $t = (-n_y, n_x)$ the tangent and $R v = (v_y, -v_x)$, an integration by
parts along the closed boundary (using $Delta G = -k^2 G$ off the diagonal) gives
$ nabla cal(D)(u) = R nabla cal(S)(partial_t u) + k^2 cal(S)(u n) , $
so only gradients of single layers are needed (`evaluate_gradient_in_domain`). Finite differences
of $A$ would amplify the tiny discontinuities of a fast evaluation (cluster boundaries, changes of
the adaptive subdivision) by $1 slash h$; the exact gradient gives $B$ outside a round wire to
$3 dot 10^(-7)$ at every point.

== Validation

Round wire (radius $a$): $Z_i = gamma I_0(gamma a) slash (2 pi a sigma I_1(gamma a))$, $gamma = sqrt(i omega mu sigma)$
@ramo; the resistance error is $2 dot 10^(-4)$ with 128 segments and converges like $h^2$. Tube
(inner radius $b$): the conductor solution $c + C_1 I_0(gamma r) + C_2 K_0(gamma r)$ with
$partial_r A = 0$ at $r = b$; error $10^(-4)$. Cylinder in a transverse field (shielding): the
interior field matches the Bessel solution to 1 %. Example 5 prints $R_"ac" slash R_"dc"$ from
10 Hz to 100 kHz against the exact curve.

= Eddy currents in 3D: H-ψ <sec-eddy3d>

== Model

mesh_bem has two 3D eddy current formulations, each written out as a *driver* (@sec-software):
*H-ψ* (this chapter; `drivers/eddy3d_hpsi`) works with a magnetic scalar potential in the air,
*E-φ* (@sec-ephi; `drivers/eddy3d_ephi`) with the electric field on both sides. @sec-compare
compares them. Both produce the same formulation-neutral result, the surface traces
$n times E$ and $H_t$ (`eddy/solution.hpp`), from which all fields, losses and coil signals follow.

In the eddy current approximation (displacement currents neglected) with time factor $e^(i omega t)$:
$ curl E = -i omega mu H, quad curl H = sigma E "(conductor)", quad curl H = 0 "(air)" . $
In a conductor $curl curl E - k^2 E = 0$ with $k^2 = -i omega mu sigma$. In the (simply connected)
air $H = H_s - nabla psi$ with a prescribed source field $H_s$ (uniform field, coils) and the reaction
potential $psi$, harmonic and decaying. At the surface $n times H$ and $mu H dot n$ are continuous.

== Maxwell–Calderón identity of a conductor

The Stratton–Chu formula for $x$ inside a conductor,
$ E(x) = -curl cal(S)(n times E) - cal(S)(n times curl E) - 1/k^2 nabla cal(S)(div_Gamma (n times curl E)), $
has, with $e = n times E$ and $j = n times curl E$, the tangential trace
$ 1/2 j + M j + n times [k^2 cal(S)(e) + nabla_Gamma V(div_Gamma e)] = 0, quad M a = "p.v." n times curl cal(S) a . $
Tested with $phi times n$ ($phi$ RWG) it becomes, with the bilinear forms of `assembly/forms.hpp`,
$ underbrace(integral.double G [k^2 e dot phi - div e div phi], "EFIE form") + underbrace(1/2 integral j dot (phi times n), "twisted mass") + underbrace(integral.double nabla_x G dot (j(y) times phi(x)), "MFIE form") = 0 . $
For a given $j$ this determines $e$ (the conductor's interior Neumann problem): it is well posed
for complex $k$.

== Coupling to the air

*Tangential field.* Write the tangential air field as an *edge cochain*: $h_e = integral_e H dot dif l$.
Since $H = H_s - nabla psi$, $h = h_s - D_0 psi$ (@eq-discrete-curl), and the RWG coefficients of
$n times H$ are exactly $-h$. Continuity of $n times H$ gives $j = i omega mu_c h$.

*Normal field.* $mu_c H_c dot n = (i slash omega) n dot curl E = -(i slash omega) div_Gamma e$ and
$mu_0 H dot n = mu_0 (H_s dot n - partial_n psi)$ give
$ q := partial_n psi = H_s dot n + i/(omega mu_0) div_Gamma e $
(a P0 function, since $div_Gamma$ of RWG is piecewise constant).

*Air.* The exterior Laplace identity (second row of $cal(C)_"ext"$) $W psi + (1/2 + K') q = 0$ is
tested with P1. $W$ has the constants in its kernel (psi is defined up to a constant); a rank one
term $alpha m m^T$ with $m_i = integral phi_i$ fixes the mean.

The full system for unknowns $(e, psi)$ is
$ mat(E_c, -i omega mu_c (1/2 T + M_c) D_0; i/(omega mu_0) (1/2 M + K)^T D_v, W + alpha m m^T) mat(e; psi) = mat(-i omega mu_c (1/2 T + M_c) h_s; -(1/2 M + K)^T q_s) $
(`drivers/eddy3d_hpsi.cpp`), where $D_v$ maps RWG coefficients to the P0 divergence.

== Surface impedance condition

When the skin depth $delta$ is much smaller than the conductor and its radii of curvature, the
field inside a conductor is locally a plane wave decaying into the material, and the tangential
fields at the surface are related by the Leontovich condition @gibson
$ E_t = Z_s n times H, quad Z_s = sqrt(i omega mu slash sigma) = (1 + i) / (sigma delta) $
(for the time factor $e^(i omega t)$; from the half-space solution $E prop e^(gamma z)$,
$gamma = sqrt(i omega mu sigma)$). Then $e = n times E = -Z_s H_t$: with $H_t = sum_j h_j w_j$ in Whitney
edge functions $w_j = n times f_j$, its Galerkin projection onto RWG is
$ M e = Z_s T h, quad h = h_s - D_0 psi + sum_a I_a Z_a, $
with the RWG mass matrix $M$ and the twisted mass $T$. These sparse rows replace the
conductor's Maxwell–Calderón rows; the air equation and the Faraday constraints are unchanged.
In the dense path $e$ is eliminated exactly (one sparse LU of $M$), leaving only $psi$ and the
handle currents. The model error against the full formulation falls like $(delta slash a)^3$ for the
dipole moment and $(delta slash a)^2$ for the losses of a sphere (400 %, 6 %, 0.1 %, 0.004 % at
$a slash delta = 1, 3, 10, 30$).

== Fields away from the surface

Once the traces are known, the fields anywhere follow from representation formulas
(`sample_fields` in `eddy/solution.hpp`; formulation-neutral). In the air, for any topology,
$ H = H_s + curl cal(S)(n times H_r) - nabla cal(S)(n dot H_r), quad
  A = A_s + mu_0 cal(S)(n times H) + i/omega curl cal(S)(e), quad B = curl A = mu_0 H, $
with the Laplace single layer $cal(S)$ (the second form follows from the normal field coupling, see
the Faraday constraint below). Inside a conductor (Helmholtz single layer $cal(S)_k$)
$ E = -curl cal(S)_k (e) - cal(S)_k (j) - 1/k^2 nabla cal(S)_k (div_Gamma j), quad
  H = i/(omega mu) curl E, quad J = sigma E . $
A *receiver coil* (a closed curve $C$ in the air) sees the flux $Phi = integral.cont_C A dot dif l$
and the induced voltage $-i omega Phi$; the reaction part of $Phi$ divided by the transmitter
current is the change of the mutual impedance measured in eddy current testing.

*Fast evaluation* (`assembly/fast_potential.cpp`). For $M$ points and $N$ surface quadrature
points a direct evaluation costs $O(M N)$ per potential. All potentials above are built from
four scalar kernels of $d = x - y$: $G$ and $G'(r) slash r dot d_c$, $c = 1, 2, 3$ (single and
vector single layers use $G$; curls, gradients and double layers the other three). The densities of
all requested potentials (basis functions times weights at the quadrature points) form the columns
of one matrix, so each kernel value is computed once for all of them. Points and quadrature points
are clustered as for H-matrices; admissible blocks are compressed by ACA and applied once
(nothing is stored), the rest directly; blocks beyond the decay length of the eddy current kernel are
skipped. One fixed quadrature rule per cell is accurate only beyond four cell diameters; closer
than that, its contribution is replaced by the adaptive quadrature (cached for the band of 1.5 to
4 diameters, subdivision below). The result equals the direct adaptive evaluation to
$10^(-8)$: 30 000 points around a ring in 5 s instead of 55 s, 72 000 points of a 2D problem
in 3 s instead of 85 s. In 2D the Bessel functions $K_0, K_1$ of the Helmholtz kernel are
evaluated along the fixed ray $gamma r$ by Horner series ($|z| <= 2$), Chebyshev tables
($2 < |z| <= 32$) and the asymptotic series, about 100 ns instead of 0.3–4 μs per value.

The time signal of a field is $u(t) = Re(hat(u) e^(i omega t))$; `mesh_bem time-series` writes it at
$N$ instants per period.

== Validation: conducting sphere

In a uniform field the field outside is a dipole: $psi = -H_0 z + D cos theta slash r^2$ with
$ D = -a^3/2 H_0 [1 - 3/(k a)^2 + 3/(k a) cot(k a)] $
(Landau & Lifshitz @landau, Sect. 59). For a coil, expand its potential near the sphere as
$sum_l A_l r^l P_l (cos theta)$ (the coefficients follow from the Taylor series of the on-axis
field); matching $H$ inside (Debye potential $j_l (k r) P_l$) and outside gives the reaction
$ B_l = -A_l a^(2l+1) (l (l + 1 - g_l))/((l+1)(l + g_l)), quad g_l = 1 + (k a j_l '(k a))/(j_l (k a)), $
which reduces to the dipole formula for $l = 1$. mesh_bem matches both with errors of 1 % at 2562
unknowns, converging like $h^2$, and the losses within 0.7 % (`src/test/test_eddy3d.cpp`).
Inside, the uniform-field solution is the TE dipole mode $E = C j_1 (k r) sin theta thin hat(phi)$,
with $C$ fixed by the continuity of $H_r = i/(omega mu) 2 C j_1 (k r) cos theta slash r$ at $r = a$; the
evaluated interior field agrees within 1.7 %, the field outside within 1 %, the flux through a
coaxial receiver coil within 1 % and $curl A = B$ to $4 dot 10^(-7)$.

== Conductors with holes: cohomology <sec-cohomology>

If a conductor is a ring, the air is not simply connected: the circulation of $H$ around the ring's
cross-section equals the net current $I$ through it, so $psi$ would be multivalued. The tangential
air field becomes
$ h = h_s - D_0 psi + sum_a I_a Z_a $
with one unknown current $I_a$ per handle and *closed, non-exact* edge cochains $Z_a$ (cohomology
generators). How mesh_bem finds them, without a volume mesh (mesh_proc `core/surface/cohomology.cpp`):

+ *Homology loops* by the tree–cotree decomposition @eppstein: a spanning tree of the primal graph, a
  spanning tree of the dual graph avoiding tree edges; the $2g$ remaining edges close one loop each.
+ *Dual cochains* $z_i$ with $z_i ("loop"_j) = delta_(i j)$: 1 on the leftover edge $i$, 0 on the
  others and on tree edges; cotree edges follow from closedness, peeling the dual tree from its leaves.
+ *Inside or outside?* Of the $2g$ loops, $g$ bound a surface inside the solid (meridians: current
  loops) and $g$ outside (longitudes: around the holes). Steps 1–2 use only the connectivity
  (mesh_proc `surface_cohomology`); this step depends on the embedding — the same mesh with other
  coordinates can swap meridians and longitudes — and uses the geometry (`classify_loops`). Push the loops slightly inside ($gamma^-$)
  and outside ($gamma^+$) and compute the linking numbers $L_(i j) = "lk"(gamma_i^-, gamma_j^+)$
  (exact polygon formula @kleninlangowski). A loop bounding inside spans a surface that no outside
  loop crosses, so the inside-bounding loops are the left null space of $L$ and the outside-bounding
  ones the right null space (Alexander duality, see @grosskotiuga). On real meshes (thin walls, long
  sliver triangles) the simple push along vertex normals can land on the wrong side; then the loops
  are pushed again adaptively — angle-weighted normals, at most 0.3 times the shortest incident edge
  and the local wall thickness, halved until every pushed point is on its side (parity of ray
  crossings) and no pushed segment crosses the surface. On Thingi10K this classifies 163 of the 178
  meshes where the simple push failed; the rest have sharp edges where no vertex-based push stays on
  its side — E-φ (@sec-ephi) needs no classification at all.
+ *Current fields* $Z_a$: combinations of the $z_i$ with period 1 on meridian $a$, 0 on the other
  meridians and on all longitudes.

The extra equations are Faraday's law along each longitude $ell$ (which bounds a surface $Sigma$ in
the air):
$ integral.cont_ell E dot dif l = -i omega Phi_Sigma . $
The left side is a sum of RWG coefficients along the edges of $ell$ (they are the edge
circulations of $E$). The flux is a line integral of the air vector potential, which is itself a
surface potential: from the representation $H = curl cal(S)(n times H) - nabla cal(S)(n dot H)$ in
the air, the normal-field coupling and $nabla cal(S)(div_Gamma e) = curl curl cal(S)(e)$,
$ Phi_Sigma = integral.cont_ell [mu_0 A_s + mu_0 cal(S)(n times H) + i/omega curl cal(S)(e)] dot dif l , $
evaluated on the loop pushed slightly into the air (`assembly/potential.cpp`,
`rwg_line_functionals`). The hypersingular term of the air equation becomes, in field form,
$D_0^T V_"vec" (D_0 psi - sum_a I_a Z_a)$ with the vector single layer $V_"vec"$ — the same as $W psi$
for single-valued $psi$.

*Validation:* a thin ring in an axial field behaves like an RL circuit,
$I = -i omega mu_0 H_0 pi R^2 slash (R_"dc" + i omega L)$, $L = mu_0 R (ln(8R slash r) - 7 slash 4)$; mesh_bem
agrees within 4 % (the polygonal cross-section of the mesh accounts for most of it) and the losses
within 1.3 %. Without the cohomology unknown the ring current would be forced to zero.

= Eddy currents in 3D: E-φ <sec-ephi>

The E-based BEM–BEM coupling of Hiptmair @hiptmair2007 (eq. 38, 46–47), with the Galerkin
discretisation of Mylonas @mylonas2015 (eq. 2.26–2.28, 2.39–2.44), extended to conductors with holes by the cohomology
columns. Driver: `drivers/eddy3d_ephi` (C++) and `mesh_bem/drivers/eddy3d_ephi.py` (Python), the
same steps in both languages.

== Model

The electric field is the primary unknown on both sides: in the conductor
$curl curl E + kappa^2 E = 0$ with $kappa^2 = i omega mu_c sigma$, in the air the reaction field
satisfies $curl curl E_r = 0$, $div E_r = 0$; $E$ is a (scaled) vector potential, $E = -i omega A$ in
the temporal gauge @hiptmair2007. With the traces $gamma_t u = n times (u times n)$ and
$gamma_N u = (curl u) times n$ the transmission conditions are
$gamma_t^+ E_r - gamma_t^- E = -gamma_t^+ E_s$ and
$1/mu_0 gamma_N^+ E_r - 1/mu_c gamma_N^- E = -1/mu_0 gamma_N^+ E_s$. In mesh_bem's kernel
convention $G = e^(i k r) slash (4 pi r)$ the conductor has $k = i kappa$ (`wavenumber_from_k2(-1j * w * mu * sigma)`).

== Calderón identities and the coupled problem

The interior and exterior Calderón identities (Hiptmair (36)–(37)) involve the Maxwell single layer
$A$, double layer $C$ and its adjoint $B = -C^T$, and the hypersingular $N$; tested with
divergence-free surface currents the terms with $nabla_Gamma V$ of the exterior identity vanish.
Subtracting the identities and inserting the transmission conditions gives for
$u = gamma_t^- E$ and $lambda = 1/mu_c gamma_N^- E$ (Hiptmair (38)):
$ lr(⟨ (1/mu_0 N^0 + 1/mu_c N^kappa) u, v ⟩) + lr(⟨ (B^0 + B^kappa) lambda, v ⟩) = f(v), $
$ lr(⟨ mu, (C^0 + C^kappa) u ⟩) + lr(⟨ mu, (mu_0 A^0 + mu_c A^kappa) lambda ⟩) = g(mu) $
for all $v in H_perp^(-1 slash 2)(curl_Gamma)$ and divergence-free $mu$. The source field is smooth in
the conductor and satisfies $curl curl E_s = 0$ there, so its own interior identities simplify the
right-hand side to $f(v) = 1/mu_0 ⟨ gamma_N E_s, v ⟩$ and
$g(mu) = ⟨ mu, gamma_t E_s ⟩$. With $E_s = -i omega mu_0 A_s$ ($curl A_s = H_s$):
$ mu_0 f(w_i) = i omega mu_0 integral_Gamma H_s dot f_i, quad
  g(f_m) = -i omega mu_0 integral_Gamma A_s dot f_m $
for the Whitney functions $w_i = n times f_i$ and the RWG functions $f_m$ (`tangential_load`).

*Ellipticity on the whole space* (Hiptmair, Theorem 12): the bilinear form is elliptic on
$H_perp^(-1 slash 2)(curl_Gamma) times H_parallel^(-1 slash 2)(div_Gamma 0, Gamma)$, *including* the
$2g$-dimensional space of harmonic (cohomology) surface fields. A conforming Galerkin method with all
of them is quasi-optimal; the combinations that are not needed physically get (asymptotically)
vanishing weight from the solve itself. No classification of the loops into inside / outside
bounding is needed — the contrast to @sec-cohomology.

== Discretisation

*Spaces.* $u$ in the Whitney edge functions $w_j = n times f_j$ (the RWG dofs read as circulations),
$lambda$ in the divergence-free RWG fields
$ lambda = curl_Gamma phi + sum_k alpha_k iota_k  arrow.r.double  bold(lambda) = T phi + Z alpha = tilde(T) mat(phi; alpha), quad tilde(T) = mat(T, Z) $
with $T$ the surface gradient of P1 (`gradient_matrix`; $curl_Gamma phi = nabla_Gamma phi times n$
has the same RWG coefficients as $nabla_Gamma phi$ has circulations) and $Z$ the $2g$ dual cochains
of the tree–cotree basis as RWG coefficients (`cochain_matrix`): closed as circulations, divergence
free as currents. This is BETL's "sparse vectors on the right and bottom of the system".

*Operators in mesh_bem's forms.* With $R u = n times u$ (so $R w_j = -f_j$) and
$curl_Gamma u = -div_Gamma(R u)$:
$ N^0 = D^T V_0 D, quad N^kappa = kappa^2 A^kappa = -"EFIE"_k, quad C = "MFIE", \
  A^0 = V_"vec,0", quad A^kappa = V_"vec",k + kappa^(-2) D^T V_k D = "EFIE"_k slash k^2 $
($D$ the RWG divergence, $V$ the P0 single layer, $V_"vec"$ the vector single layer — Laplace at
$k = 0$, Helmholtz at $k$ — and "EFIE", "MFIE" the forms of `assembly/forms.hpp`). The sign of $C$
follows the test / trial orientation of the MFIE form; it was fixed by inserting accurate H-ψ traces
into both rows (residual $2 dot 10^(-3)$ with $C = "MFIE"$, 0.44 with the opposite sign). The $k = 0$
operators couple all conductors (the air), the $k_c$ ones act within conductor $c$.

*System.* With $lambda' = mu_0 lambda$ (the scaling of @mylonas2015, $mu_r = mu_c slash mu_0$):
$ mat(N^0 + N^kappa slash mu_r, -"MFIE"^T tilde(T); tilde(T)^T "MFIE", tilde(T)^T (A^0 + mu_r A^kappa) tilde(T) + alpha m m^T) mat(u; y) = mat(i omega mu_0 ⟨ H_s, f_i ⟩; -i omega mu_0 tilde(T)^T ⟨ A_s, f_m ⟩) $
with one mean-value term per connected surface ($phi$ is defined up to a constant on each). Dense:
LU; H-matrices: GMRES with the near-field preconditioner (the stabilisation contributes its diagonal
to the near field).

*Traces.* $n times E = n times sum u_j w_j = -sum u_j f_j$, so $e = -u$; and
$lambda = 1/mu_c (curl E) times n = i omega n times H$ with the RWG coefficients of $n times H$ being
$-h$, so $h = i/(omega mu_0) tilde(T) y$. These go into the same `EddySolution` as H-ψ's traces.

== Validation

- Sphere in a uniform field: $O(h^2)$ to the Landau–Lifshitz dipole like H-ψ (reaction field 14 %,
  3.8 %, 0.97 %, 0.24 % at 80–5120 triangles), losses $1.6195 dot 10^(-6)$ W vs exact $1.6222 dot 10^(-6)$ W.
- Permeable sphere in a loop coil ($a = 5$ cm, $sigma = 2 dot 10^6$ S/m, $mu_r = 10$, 10 kHz, loop
  $R = 6.5$ cm, 1 kA): 547.8 / 608.0 / 621.4 W at 128 / 512 / 2048 triangles; the multipole solution
  gives 626.3 W.
- Thin ring in an axial field (genus 1): matches H-ψ (fields to $2 dot 10^(-3)$) and approaches the RL
  circuit model with refinement.
- Thingi10K mesh 68814 (two bodies, genus 9 + 1): H-ψ stops in the loop classification, E-φ solves
  it (2532 unknowns, 8 s).

== Surface impedance condition

For skin depths small against the conductor, a conductor can carry the Leontovich condition instead of
its interior Calderón identities (`impedance_bc`, per conductor, off by default; the full model is the
E-φ coupling above and is needed whenever the field penetrates the conductor noticeably). Its own terms
in the two rows are, at the exact solution, what its interior identities reduce to: the identity terms
$ (N^kappa slash mu_r) u - "MFIE"_k^T lambda' = 1/2 M_times lambda', quad
  tilde(T)^T ("MFIE"_k u + mu_r A^kappa lambda') = -1/2 tilde(T)^T M_times u $
($M_times$ the twisted mass $⟨f_i, f_j times n⟩$; checked on full solutions, residuals $2 dot 10^(-3)$
and $10^(-2)$). Without the interior identities only the exterior ones remain; the Leontovich condition
$E_t = Z_s n times H$, $Z_s = sqrt(i omega mu_c slash sigma)$, in the discrete form of H-ψ
($M e = Z_s M_times h$) turns the first identity term into a local term in $u$:
$ mat(N^0 + (i omega mu_0) / (2 Z_s) M, -"MFIE"_0^T tilde(T); tilde(T)^T ("MFIE"_0 - 1/2 M_times), tilde(T)^T A^0 tilde(T) + alpha m m^T) $
(the conductor's blocks; no operators at $k_c$). Conductors with and without the condition can be
mixed. Validation: on a sphere at $a slash delta approx 54$ the E-φ and H-ψ impedance solutions
converge to each other ($4 dot 10^(-5)$, $5 dot 10^(-6)$, $7 dot 10^(-7)$ in the losses at 320, 1280
and 5120 triangles) while both differ from the full model by its model error (0.2 %); on a ring and on
mixed scenes the difference to H-ψ equals that of the full models and shrinks with refinement.

Not yet in the E-φ drivers: driven rings (a prescribed net current
fixes the weight of the cohomology field winding around the ring, Hiptmair Remark 2 — the only place
E-φ would need the classification) and voltage-driven wires.

= H-ψ and E-φ compared <sec-compare>

#table(
  columns: (auto, 1fr, 1fr),
  stroke: 0.4pt,
  inset: 5pt,
  [], [*H-ψ* (@sec-eddy3d)], [*E-φ* (@sec-ephi)],
  [air], [magnetic scalar potential $psi$ (P1), exterior Laplace identity], [vector potential (E), exterior Maxwell identity at $k = 0$],
  [conductor], [Maxwell–Calderón, unknown $e = n times E$ (RWG); or impedance condition], [interior Calderón at $k_c$, unknown $u = gamma_t E$ (Whitney); or impedance condition],
  [unknowns], [$n_"RWG" + n_"P1" + g$], [$n_"RWG" + n_"P1" + 2g$],
  [topology], [cohomology *and* classification (linking numbers of pushed loops: geometric, can fail on thin walls and sharp edges), Faraday loops in the air], [cohomology from the connectivity only; all $2g$ fields, no classification],
  [operators], [W (or $C_d^T V_0 C_d$), K, EFIE, MFIE, line functionals], [$V_0$, $V_"vec,0"$, MFIE ($k = 0$ and $k_c$), EFIE],
  [cost], [fewer dense blocks; cheapest with the impedance condition], [about 2× the H-ψ assembly on the same mesh (more operator pairs), same order; with the impedance condition no $k_c$ operators],
  [extras], [driven rings, voltage-driven wires], [—],
)

*Cross-check.* The two formulations share no unknowns and different operators, so their agreement
is evidence (not proof) that both are right. `drivers/eddy3d_compare` solves a scene with both and
compares only gauge-invariant quantities ($E$ in the air is not unique in the eddy current model):
$n times E$ and $H_t$ on the surfaces (L2), the losses, $B$ in the air, $E$ and $J$ just inside, the
EMF of receiver loops and the net current through each hole (the circulation of $H$ around the tube,
which reproduces H-ψ's own current unknowns to $10^(-16)$). Under uniform refinement the differences
shrink at the discretisation rate:

#table(
  columns: (auto, auto, auto, auto),
  stroke: 0.4pt,
  inset: 5pt,
  [ring $R = 10$ cm, $r = 1$ cm, 10 Hz], [32 × 8], [refined once], [rate],
  [$n times E$ (surface L2)], [$1.14 dot 10^(-2)$], [$4.13 dot 10^(-3)$], [1.46],
  [$H_t$ (surface L2)], [$9.22 dot 10^(-3)$], [$4.02 dot 10^(-3)$], [1.20],
  [losses], [$1.69 dot 10^(-2)$], [$6.53 dot 10^(-3)$], [1.37],
  [$B$ (air points)], [$1.80 dot 10^(-4)$], [$6.18 dot 10^(-5)$], [1.54],
  [$E$, $J$ (inside points)], [$1.14 dot 10^(-2)$], [$3.90 dot 10^(-3)$], [1.54],
  [handle current], [$1.13 dot 10^(-2)$], [$3.92 dot 10^(-3)$], [1.53],
)

On the sphere the two agree better than either agrees with the exact solution
($2.5 dot 10^(-6)$ vs $2.4 dot 10^(-3)$ for the reaction field at 5120 triangles). $B dot n$ from the
cell-wise divergence of $n times E$ is reported too but converges slowly: its L2 norm is not
controlled by either formulation's energy norm.

*When to use which.* H-ψ for small skin depths (impedance condition), driven rings and wire
circuits; E-φ for conductors with complicated topology (many handles, thin walls, CAD meshes with
slivers), where the classification of the loops is fragile, and as an independent check.

= Software design <sec-software>

== Where templates stop

Heavy template metaprogramming across an entire BEM library leads to very long compile times.
mesh_bem uses templates only where they pay: in the innermost loops, which must inline completely.
That layer is
#block(inset: (left: 1em))[`integrate_pair<Form, TestCell, TrialCell>` — form (kernel × bilinear form), and the *pair*
of cell types (triangle/triangle, triangle/quad, quad/triangle, quad/quad, segment/segment).]
Everything above it is not a template on the form: `Evaluator<T>` is an abstract interface
(`assembly/evaluator.hpp`) returning blocks of matrix entries; H-matrices, dense assembly, solvers
and bindings use only that interface. The templates are instantiated explicitly in one translation
unit per kernel family (`assembly/inst_*.cpp`), which nobcpp compiles in parallel; changing a kernel
recompiles one file. Eigen is included only by `linalg/dense_eigen_*.cpp`. A clean release build
of the library takes about 40 s on 4 cores; an incremental change to one kernel 3–5 s.

== Building blocks and drivers

A simulation is a *driver*: a script (Python) or a function with the same steps (C++) that
composes the formulation from building blocks, so every step is visible and can be changed:

+ *scene* — the mesh (mesh_io; edited with mesh_proc: transforms, rotations, merges, raw
  connectivity), bodies and orientation (from domain tags or from the geometry,
  `mesh_proc.solid_bodies`), materials, sources (coils as line meshes, uniform fields, wires) and
  the physical constants (`EddyScene`, $mu_0$ included);
+ *spaces and topology* — `Surface`, P0 / P1 / RWG, `surface_cohomology` (and `classify_loops`
  where a formulation needs it);
+ *operators* — `assemble(kind, test, trial, k, compression)` for every boundary integral operator
  with its kernel, sparse couplings (`gradient_matrix`, `divergence_matrix`, `mass`,
  `cochain_matrix`);
+ *compression* — `Dense()` or `HMatrix(eps, eta, leaf_size, max_rank, aca_min_size)`: the H-matrix
  fills its admissible blocks by ACA with QR / SVD recompression;
+ *system* — operators compose without copies (`+`, `-`, scalar `*`, `@`, `.T`, `block`, `rank_one`;
  `linalg/linear_operator.hpp`): the composed operator applies its parts, the near field of the
  parts feeds the preconditioner;
+ *solver* — `lu_factor`, or `gmres` with `preconditioner` (near-field ILU / LU);
+ *result* — the surface traces as a formulation-neutral `EddySolution` (`eddy/solution.hpp`):
  losses, fields anywhere, receiver coils, save / load.

In Python the operators are handles to the C++ objects (H-matrices never cross into Python); the
drivers `mesh_bem.drivers.eddy3d_hpsi`, `eddy3d_ephi` and `eddy3d_compare` have `run(...)` and a
command line, and their C++ twins (`drivers/eddy3d_hpsi.cpp`, `drivers/eddy3d_ephi.cpp`;
`mesh_bem.cpp_drivers` in Python, `mesh_bem eddy3d --formulation hpsi|ephi` on the command line)
agree with them to rounding. The same holds in 2D and for scalar transmission problems:
`drivers/eddy2d` maps an `Eddy2DScene` to a transmission problem (domains with $alpha$, $k$ and
floating constants; the sources as incident fields) and calls `drivers/transmission_stf`, the
single-trace formulation written out from `assemble`, `domain_traces`, `scalar_load` and
`normal_load`; the results are an `Eddy2DSolution` / `TransmissionSolution` with their evaluation.
Tests, the scaling study and the examples call the drivers. Meshes are read and written with mesh_io (VTU).

== Profiling

`core/profile.hpp` records nested wall-clock sections, their call counts and the process memory
(RSS) at their end, plus the size of the big data structures (dense matrices, H-matrices).
`--profile` on the command line prints the table and adds it to the JSON summary.

== GPU acceleration

The two target cards are an NVIDIA GTX 1080 Ti (Pascal, `sm_61`, 11 GB, FP64 at 1/32 of FP32) and an
AMD RX 9070 XT (RDNA 4, `gfx1201`, 16 GB, slow FP64 as well).

- *Portability:* one source, `src/gpu/pair_engine.cu`, compiled by `hipcc` or `nvcc`; the runtime APIs
  are bridged by macros in `gpu_compat.hpp`. The rest of mesh_bem sees only the plain C++ interface
  `mesh_bem/gpu/gpu.hpp`, so neither device compiler has to digest the C++23 code base. Build option
  `--gpu=auto|hip|cuda|off`; without a backend or a device everything runs on the CPU (`MESH_BEM_GPU=0`
  forces that at run time).
- *What runs on the GPU:* the local matrices of cell pairs, $A_"loc"[i][j]$, for 3D Laplace / Helmholtz
  kernels and every 3D form (SL, DL, ADL, HS, EFIE, MFIE, VSL) on triangle meshes with P0, P1 and RWG
  functions — the unit of work of the H-matrix near field and of dense assembly. `Evaluator::
  local_matrices()` takes batches of pairs; the CPU lists the pairs (about $5 dot 10^5$ per batch) and
  scatters the local matrices into the blocks.
- *Same quadrature as the CPU:* the CPU builds per-cell tables of the far / mid / near rules (points,
  normals, weights times surface element, basis values) with the CPU's own `eval_basis`. For the
  touching pairs it sends affine coefficients: on a flat triangle the geometry and all basis functions
  (P0, P1, RWG with the Piola map) are affine in the reference coordinates, so sampling them at the three
  reference vertices describes them exactly. The device repeats the vertex matching and the maps of
  the Sauter–Schwab rules. CPU and GPU local matrices agree to $10^(-14)$ relative (test
  `gpu_local_matrices_match_cpu`).
- *Mapping:* far pairs (49 point pairs) one thread each; mid (625) and near (2401) pairs share 4 and 16
  threads, touching pairs (1250–3750 points) 32 threads, which reduce their partial sums in shared
  memory. Without this split the few thousand long singular and near pairs per batch leave the GPU
  mostly idle.
- *Precision:* double by default. `MESH_BEM_GPU_FP32_FAR=1` evaluates kernel and form of the far-rule
  pairs in single precision (geometry $x - y$ and the sums over test points in double): 5–6 times faster
  there, relative errors $approx 10^(-7)$, below the ACA tolerance.
- *Measured* (doc/benchmarks): with a slow CPU (3 cores) dense assembly becomes 12 times and the full
  eddy current H-matrix solve 2.5 times faster; next to 16 Zen 2 cores, whose FP64 throughput is about
  that of the RX 9070 XT, 10–20 % (full BEM), while the cheap P0 / P1 operators of the impedance
  condition are slightly slower on the GPU.

Next steps, in the order of their expected gain:
- ACA on the GPU: batch the row and column requests of many blocks into one launch, or a point-based
  ACA on the quadrature points (the remaining assembly cost on a slow CPU);
- overlap: list and scatter the next batch while the GPU integrates the current one;
- decide per operator whether the GPU pays (measured throughput of both sides);
- GPU matrix-vector products with the H-matrix resident on the device (GMRES), and FP32 for mid pairs
  where the ACA tolerance allows it.

= Limitations and next steps

- E-φ: driven rings and voltage-driven wires are only in H-ψ so far.
- Conductors must be surrounded by air in 3D (touching conductors with different $sigma$ need the
  multi-trace version of the Maxwell part); permeable non-conducting regions in 3D are not modelled
  yet (the transmission solver handles them in the magnetostatic limit).
- Low frequency breakdown: for $|k| h << 1$ the EFIE part loses accuracy (loop–star or
  augmented formulations would fix it).
- The near-field preconditioner is algebraic; Calderón preconditioning or an H-LU would make the
  iteration counts independent of $h$.
- For small problems (a few thousand unknowns) most of a P1 H-matrix is near field; the gain over
  dense assembly appears from about $10^4$ unknowns on.
- Curved (higher order) cells: the geometry layer is templated on the cell, adding `Tri6` /
  `Quad9` is local.

#bibliography("references.yml", title: "References")

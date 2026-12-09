#pragma once
// FormEvaluator<Form>: the Evaluator implementation for one bilinear form. Template
// definitions; only included by inst_*.cpp which instantiate it explicitly.
#include <mesh_bem/assembly/evaluator.hpp>
#include <mesh_bem/assembly/forms.hpp>
#include <mesh_bem/assembly/pair_integrator.hpp>

#include <mesh_bem/core/profile.hpp>
#include <mesh_bem/gpu/gpu.hpp>

#include <atomic>
#include <memory>
#include <optional>
#include <mutex>

namespace mesh_tools::bem
{

template <class Form> class FormEvaluator final : public Evaluator<typename Form::T>
{
  public:
    using T = typename Form::T;
    FormEvaluator(Form f, SpacePtr test, SpacePtr trial, QuadOptions q)
        : form_(std::move(f)), test_(std::move(test)), trial_(std::move(trial)), quad_(q)
    {
        MESH_BEM_CHECK(test_->mesh == trial_->mesh || test_->mesh->dim == trial_->mesh->dim,
                    "test and trial spaces need the same kind of mesh");
        build_far_cache(*test_, test_far_);
        if (trial_ == test_)
        {
            same_spaces_ = true;
        }
        else
        {
            build_far_cache(*trial_, trial_far_);
        }
    }
    int rows() const override
    {
        return test_->ndofs;
    }
    int cols() const override
    {
        return trial_->ndofs;
    }
    double decay_rate() const override
    {
        if constexpr (requires { form_.kernel.k; })
        {
            return std::max(0.0, std::imag(cplx(form_.kernel.k)));
        }
        return 0.0;
    }
    const Space& test_space() const override
    {
        return *test_;
    }
    const Space& trial_space() const override
    {
        return *trial_;
    }

    // local matrix of a pair of slots
    void local_matrix(int sx, int sy, T* A) const override
    {
        // Most pairs are far apart: use the quadrature data cached per cell (points,
        // weights, basis values of the far-field rule) instead of recomputing them for
        // every pair. Same criterion and rule as integrate_separated_pair.
        const FarCache& test_cache = test_far_;
        const FarCache& trial_cache = same_spaces_ ? test_far_ : trial_far_;
        const double distance = norm(test_cache.center[sx] - trial_cache.center[sy]);
        const double size = std::max(test_cache.diameter[sx], trial_cache.diameter[sy]);
        if (distance >= quad_.far_ratio * size)
        {
            const int num_test = test_->nlocal(sx), num_trial = trial_->nlocal(sy);
            for (int i = 0; i < num_test * num_trial; ++i)
            {
                A[i] = T{};
            }
            const int test_begin = test_cache.offset[sx], test_end = test_cache.offset[sx + 1];
            const int trial_begin = trial_cache.offset[sy], trial_end = trial_cache.offset[sy + 1];
            for (int p = test_begin; p < test_end; ++p)
            {
                const double test_weight = test_cache.weight[p];
                for (int q = trial_begin; q < trial_end; ++q)
                {
                    form_(test_cache.point[p], trial_cache.point[q], test_cache.basis[p], trial_cache.basis[q],
                          test_weight * trial_cache.weight[q], A);
                }
            }
            return;
        }
        const Mesh& mx = *test_->mesh;
        const Mesh& my = *trial_->mesh;
        const int cx = test_->cells[sx], cy = trial_->cells[sy];
        const LocalBasis bx = local_basis(*test_, sx), by = local_basis(*trial_, sy);
        const int* ix = mx.cells[cx].data();
        const int* iy = my.cells[cy].data();
        // cells of different meshes never share nodes
        int fake[4] = {-1, -2, -3, -4};
        if (&mx != &my)
        {
            iy = fake;
        }
        auto go = [&]<class CX, class CY>() {
            integrate_pair<Form, CX, CY>(form_, cell_geo<CX>(mx, cx), ix, bx, cell_geo<CY>(my, cy), iy, by, quad_, A);
        };
        const CellType tx = mx.types[cx], ty = my.types[cy];
        if constexpr (Form::dim == 2)
        {
            go.template operator()<Seg2, Seg2>();
        }
        else
        {
            if (tx == CellType::Tri3 && ty == CellType::Tri3)
            {
                go.template operator()<Tri3, Tri3>();
            }
            else if (tx == CellType::Tri3)
            {
                go.template operator()<Tri3, Quad4>();
            }
            else if (ty == CellType::Tri3)
            {
                go.template operator()<Quad4, Tri3>();
            }
            else
            {
                go.template operator()<Quad4, Quad4>();
            }
        }
    }

    // Entries A(I, J): every pair of cells touching a row dof and a column dof is integrated
    // once and scattered into the requested entries.
    void block(std::span<const int> I, std::span<const int> J, T* out) const override
    {
        const size_t m = I.size(), n = J.size();
        std::fill(out, out + m * n, T{});
        // Per-thread scratch, kept between calls: position of a dof in I / J (-1: not
        // requested) and "cell already listed" marks. Only the touched entries are reset
        // at the end, so a call costs O(|I| + |J| + cell pairs), not O(number of dofs) -
        // essential for ACA, which asks for single rows and columns thousands of times.
        struct Scratch
        {
            std::vector<int> row_position, col_position;
            std::vector<char> test_marked, trial_marked;
            std::vector<int> test_slots, trial_slots;
        };
        thread_local Scratch scratch;
        auto grow = [](auto& v, size_t size, auto fill) {
            if (v.size() < size)
            {
                v.resize(size, fill);
            }
        };
        grow(scratch.row_position, size_t(test_->ndofs), -1);
        grow(scratch.col_position, size_t(trial_->ndofs), -1);
        grow(scratch.test_marked, test_->cells.size(), char(0));
        grow(scratch.trial_marked, trial_->cells.size(), char(0));
        auto& row_position = scratch.row_position;
        auto& col_position = scratch.col_position;
        auto& test_slots = scratch.test_slots;
        auto& trial_slots = scratch.trial_slots;
        test_slots.clear();
        trial_slots.clear();
        for (size_t i = 0; i < m; ++i)
        {
            row_position[I[i]] = int(i);
            for (int slot : test_->dof_slots[I[i]])
            {
                if (!scratch.test_marked[slot])
                {
                    scratch.test_marked[slot] = 1;
                    test_slots.push_back(slot);
                }
            }
        }
        for (size_t j = 0; j < n; ++j)
        {
            col_position[J[j]] = int(j);
            for (int slot : trial_->dof_slots[J[j]])
            {
                if (!scratch.trial_marked[slot])
                {
                    scratch.trial_marked[slot] = 1;
                    trial_slots.push_back(slot);
                }
            }
        }
        T local_matrix_values[16];
        for (int a : test_slots)
        {
            const auto& test_dofs = test_->dofs[a];
            const int num_test = test_->nlocal(a);
            for (int b : trial_slots)
            {
                const auto& trial_dofs = trial_->dofs[b];
                const int num_trial = trial_->nlocal(b);
                local_matrix(a, b, local_matrix_values);
                for (int i = 0; i < num_test; ++i)
                {
                    if (test_dofs[i] < 0 || row_position[test_dofs[i]] < 0)
                    {
                        continue;
                    }
                    for (int j = 0; j < num_trial; ++j)
                    {
                        if (trial_dofs[j] < 0 || col_position[trial_dofs[j]] < 0)
                        {
                            continue;
                        }
                        out[size_t(col_position[trial_dofs[j]]) * m + row_position[test_dofs[i]]] +=
                            local_matrix_values[i * num_trial + j];
                    }
                }
            }
        }
        // restore the scratch invariants
        for (int i : I)
        {
            row_position[i] = -1;
        }
        for (int j : J)
        {
            col_position[j] = -1;
        }
        for (int slot : test_slots)
        {
            scratch.test_marked[slot] = 0;
        }
        for (int slot : trial_slots)
        {
            scratch.trial_marked[slot] = 0;
        }
    }

    Matrix<T> dense() const override
    {
        const std::string label = std::string(form_name(Form::kind)) + (Form::dim == 2 ? " 2D " : " 3D ") +
                                  std::to_string(rows()) + "x" + std::to_string(cols());
        profile::Scope scope("assemble " + label);
        Matrix<T> M(rows(), cols());
        profile::record_memory("matrix", M.data.size() * sizeof(T));
        const int ns = int(test_->cells.size());
        const int nt = int(trial_->cells.size());
        const size_t ld = size_t(rows());
        if (offloads())
        {
            // GPU: all pairs of a band of test cells per batch, then scatter on the CPU
            const int band = std::max(1, int(batch_pairs / std::max(nt, 1)));
            std::vector<SlotPair> pairs;
            std::vector<T> values;
            for (int a0 = 0; a0 < ns; a0 += band)
            {
                const int a1 = std::min(ns, a0 + band);
                pairs.resize(size_t(a1 - a0) * nt);
                for (int a = a0; a < a1; ++a)
                {
                    for (int b = 0; b < nt; ++b)
                    {
                        pairs[size_t(a - a0) * nt + b] = {a, b};
                    }
                }
                values.resize(pairs.size() * local_matrix_capacity);
                local_matrices(pairs, values.data());
#pragma omp parallel for schedule(dynamic, 4)
                for (int a = a0; a < a1; ++a)
                {
                    for (int b = 0; b < nt; ++b)
                    {
                        scatter_dense(M, ld, a, b, values.data() + (size_t(a - a0) * nt + b) * local_matrix_capacity);
                    }
                }
            }
            return M;
        }
#pragma omp parallel for schedule(dynamic, 4)
        for (int a = 0; a < ns; ++a)
        {
            T A[16];
            for (int b = 0; b < nt; ++b)
            {
                local_matrix(a, b, A);
                scatter_dense(M, ld, a, b, A);
            }
        }
        return M;
    }

    // add the local matrix of slots (a, b) to the dense matrix (atomic: neighbouring cells
    // share dofs)
    void scatter_dense(Matrix<T>& M, size_t ld, int a, int b, const T* A) const
    {
        {
            {
                const auto& dx = test_->dofs[a];
                const int nx = test_->nlocal(a);
                const auto& dy = trial_->dofs[b];
                const int ny = trial_->nlocal(b);
                for (int i = 0; i < nx; ++i)
                {
                    if (dx[i] < 0)
                    {
                        continue;
                    }
                    for (int j = 0; j < ny; ++j)
                    {
                        if (dy[j] < 0)
                        {
                            continue;
                        }
                        T& dst = M.data[size_t(dy[j]) * ld + dx[i]];
                        if constexpr (is_complex_v<T>)
                        {
                            double* p = reinterpret_cast<double*>(&dst);
#pragma omp atomic
                            p[0] += A[i * ny + j].real();
#pragma omp atomic
                            p[1] += A[i * ny + j].imag();
                        }
                        else
                        {
#pragma omp atomic
                            dst += A[i * ny + j];
                        }
                    }
                }
            }
        }
    }

    // ------------------------------------------------------------------ GPU offload
    bool offloads() const override
    {
        return gpu_engine() != nullptr;
    }

    void local_matrices(std::span<const SlotPair> pairs, T* out) const override
    {
        gpu::PairEngine* engine = gpu_engine();
        if (!engine || pairs.size() < gpu::min_pairs())
        {
            Evaluator<T>::local_matrices(pairs, out);
            return;
        }
        // classify every pair: rule 0 / 1 / 2 (separated: far, mid, near) for the GPU, or
        // touching (singular quadrature on the CPU). Same criteria as local_matrix().
        const std::ptrdiff_t n = std::ptrdiff_t(pairs.size());
        std::optional<profile::Scope> classify_scope;
        classify_scope.emplace("classify");
        std::vector<unsigned char> kind(pairs.size());
        const bool same_mesh = test_->mesh == trial_->mesh;
        const FarCache& tc = test_far_;
        const FarCache& rc = same_spaces_ ? test_far_ : trial_far_;
#pragma omp parallel for schedule(static)
        for (std::ptrdiff_t k = 0; k < n; ++k)
        {
            const int a = pairs[k].test, b = pairs[k].trial;
            const double distance = norm(tc.center[a] - rc.center[b]);
            const double size = std::max(tc.diameter[a], rc.diameter[b]);
            if (distance >= quad_.far_ratio * size)
            {
                kind[k] = 0;
                continue;
            }
            if (same_mesh)
            {
                const auto& cx = test_->mesh->cells[test_->cells[a]];
                const auto& cy = trial_->mesh->cells[trial_->cells[b]];
                bool touching = false;
                for (int u = 0; u < 3; ++u)
                {
                    for (int v = 0; v < 3; ++v)
                    {
                        touching |= cx[u] == cy[v];
                    }
                }
                if (touching)
                {
                    kind[k] = 3;
                    continue;
                }
            }
            kind[k] = distance >= quad_.near_ratio * size ? 1 : 2;
        }
        // counting sort: GPU pairs grouped by kind; touching pairs on the GPU too if the
        // engine has the singular rules, else in a list for the CPU
        size_t count[4] = {0, 0, 0, 0};
        for (unsigned char c : kind)
        {
            ++count[c];
        }
        const bool singular_on_gpu = engine->singular();
        const size_t num_gpu = count[0] + count[1] + count[2] + (singular_on_gpu ? count[3] : 0);
        if (num_gpu < gpu::min_pairs())
        {
            Evaluator<T>::local_matrices(pairs, out);
            return;
        }
        std::vector<int> gpu_test(num_gpu), gpu_trial(num_gpu), gpu_index(num_gpu), cpu_index;
        size_t next[4] = {0, count[0], count[0] + count[1], count[0] + count[1] + count[2]};
        if (!singular_on_gpu)
        {
            cpu_index.reserve(count[3]);
        }
        for (std::ptrdiff_t k = 0; k < n; ++k)
        {
            if (kind[k] == 3 && !singular_on_gpu)
            {
                cpu_index.push_back(int(k));
                continue;
            }
            const size_t slot = next[kind[k]]++;
            gpu_test[slot] = pairs[k].test;
            gpu_trial[slot] = pairs[k].trial;
            gpu_index[slot] = int(k);
        }
        classify_scope.reset();
        std::lock_guard<std::mutex> lock(gpu_->mutex);
        std::optional<profile::Scope> submit_scope;
        submit_scope.emplace("submit");
        const size_t submitted[4] = {count[0], count[1], count[2], singular_on_gpu ? count[3] : 0};
        engine->submit(gpu_test.data(), gpu_trial.data(), submitted);
        // touching pairs on the CPU (if not on the GPU) while the GPU works
        std::optional<profile::Scope> cpu_scope;
cpu_scope.emplace("touching pairs (CPU)");
        const std::ptrdiff_t num_cpu = std::ptrdiff_t(cpu_index.size());
#pragma omp parallel for schedule(dynamic, 16)
        for (std::ptrdiff_t q = 0; q < num_cpu; ++q)
        {
            const int k = cpu_index[q];
            local_matrix(pairs[k].test, pairs[k].trial, out + size_t(k) * local_matrix_capacity);
        }
        cpu_scope.reset();
        std::optional<profile::Scope> wait_scope;
wait_scope.emplace("wait for GPU");
        const double* results = engine->wait();
        wait_scope.reset();
        profile::Scope copy_scope("copy results");
        const int stride = engine->result_stride();
        const int entries = gpu_->nlocal_test * gpu_->nlocal_trial;
#pragma omp parallel for schedule(static)
        for (std::ptrdiff_t m = 0; m < std::ptrdiff_t(num_gpu); ++m)
        {
            const double* src = results + size_t(m) * stride;
            T* dst = out + size_t(gpu_index[m]) * local_matrix_capacity;
            for (int e = 0; e < entries; ++e)
            {
                if constexpr (is_complex_v<T>)
                {
                    dst[e] = T(src[2 * e], src[2 * e + 1]);
                }
                else
                {
                    dst[e] = src[e];
                }
            }
        }
    }

    // pairs per batch for callers that assemble many pairs (bounded memory)
    static constexpr size_t batch_pairs = size_t(1) << 19;

  private:
    // Per cell (slot): the points of the far-field rule with geometry, weight * J and basis
    // values, the cell centre and diameter. Flat arrays, cell k owns [offset[k], offset[k+1]).
    struct FarCache
    {
        std::vector<int> offset;
        std::vector<PointGeo> point;
        std::vector<BasisAt> basis;
        std::vector<double> weight;
        std::vector<Vec3> center;
        std::vector<double> diameter;
    };

    void build_far_cache(const Space& space, FarCache& cache) const
    {
        const Mesh& mesh = *space.mesh;
        const int num_slots = int(space.cells.size());
        cache.offset.assign(num_slots + 1, 0);
        cache.center.resize(num_slots);
        cache.diameter.resize(num_slots);
        for (int k = 0; k < num_slots; ++k)
        {
            const CellType type = mesh.types[space.cells[k]];
            cache.offset[k + 1] = cache.offset[k] + int(detail::regular_rule(type, quad_.far).size());
        }
        cache.point.resize(cache.offset.back());
        cache.basis.resize(cache.offset.back());
        cache.weight.resize(cache.offset.back());
#pragma omp parallel for schedule(static)
        for (int k = 0; k < num_slots; ++k)
        {
            const int cell = space.cells[k];
            const LocalBasis basis = local_basis(space, k);
            auto fill = [&]<class C>() {
                const CellGeo<C> geometry = cell_geo<C>(mesh, cell);
                const quad::Rule2D& rule = detail::regular_rule(C::type, quad_.far);
                for (size_t q = 0; q < rule.size(); ++q)
                {
                    const int index = cache.offset[k] + int(q);
                    cache.point[index] = geometry.eval(rule.x[q]);
                    eval_basis<C>(basis, rule.x[q], cache.point[index], cache.basis[index]);
                    cache.weight[index] = rule.w[q] * cache.point[index].J;
                }
                cache.center[k] = geometry.center();
                cache.diameter[k] = geometry.diameter();
            };
            switch (mesh.types[cell])
            {
            case CellType::Seg2:
                fill.template operator()<Seg2>();
                break;
            case CellType::Tri3:
                fill.template operator()<Tri3>();
                break;
            case CellType::Quad4:
                fill.template operator()<Quad4>();
                break;
            }
        }
    }

    // The GPU engine, created on first use if a GPU is enabled and the operator is supported
    // there: 3D Laplace / Helmholtz kernel, triangles only (uniform local sizes).
    struct GpuState
    {
        std::once_flag once;
        std::mutex mutex; // one batch at a time per operator
        std::unique_ptr<gpu::PairEngine> engine;
        int nlocal_test = 0, nlocal_trial = 0;
    };

    gpu::PairEngine* gpu_engine() const
    {
        if constexpr (Form::dim != 3)
        {
            return nullptr;
        }
        else
        {
            if (!gpu::enabled())
            {
                return nullptr;
            }
            std::call_once(gpu_->once, [this] { create_gpu_engine(); });
            return gpu_->engine.get();
        }
    }

    void create_gpu_engine() const
    {
        auto all_triangles = [](const Space& s) {
            for (int c : s.cells)
            {
                if (s.mesh->types[c] != CellType::Tri3)
                {
                    return false;
                }
            }
            return !s.cells.empty();
        };
        if (!all_triangles(*test_) || !all_triangles(*trial_))
        {
            return;
        }
        profile::Scope scope("GPU tables");
        gpu::SpaceTable test_table, trial_table;
        build_gpu_table(*test_, test_table);
        if (!same_spaces_)
        {
            build_gpu_table(*trial_, trial_table);
        }
        gpu::OperatorDesc desc;
        desc.form = gpu::Form(int(Form::kind));
        if constexpr (requires { form_.kernel.k; })
        {
            desc.helmholtz = true;
            desc.k_re = std::real(cplx(form_.kernel.k));
            desc.k_im = std::imag(cplx(form_.kernel.k));
        }
        // touching pairs only exist on a common mesh
        if (test_->mesh == trial_->mesh)
        {
            const quad::Adjacency adjacency[3] = {quad::Adjacency::Vertex, quad::Adjacency::Edge,
                                                  quad::Adjacency::Coincident};
            for (int a = 0; a < 3; ++a)
            {
                const quad::PairRule2D& rule = quad::sauter_schwab_triangle(adjacency[a], quad_.singular);
                auto& out = desc.singular_rules[a];
                for (size_t q = 0; q < rule.size(); ++q)
                {
                    out.insert(out.end(), {rule.x[q][0], rule.x[q][1], rule.y[q][0], rule.y[q][1], rule.w[q]});
                }
            }
        }
        gpu_->engine = gpu::PairEngine::create(desc, test_table, same_spaces_ ? test_table : trial_table);
        gpu_->nlocal_test = test_table.nlocal;
        gpu_->nlocal_trial = same_spaces_ ? test_table.nlocal : trial_table.nlocal;
    }

    // the points of the far / mid / near rule of every slot, as integrate_separated_pair uses them
    void build_gpu_table(const Space& space, gpu::SpaceTable& table) const
    {
        const Mesh& mesh = *space.mesh;
        const int num_slots = int(space.cells.size());
        table.num_slots = num_slots;
        table.nlocal = space.nlocal(0);
        const int nl = table.nlocal, stride = table.stride();
        table.center.resize(3 * size_t(num_slots));
        table.diameter.resize(num_slots);
        table.cells.assign(size_t(num_slots) * table.cell_stride(), 0.0);
        table.nodes.resize(3 * size_t(num_slots));
        const int orders[3] = {quad_.far, quad_.mid, quad_.near};
        for (int rule_index = 0; rule_index < 3; ++rule_index)
        {
            const quad::Rule2D& rule = detail::regular_rule(CellType::Tri3, orders[rule_index]);
            const int np = int(rule.size());
            auto& offset = table.offset[rule_index];
            auto& points = table.points[rule_index];
            offset.resize(num_slots + 1);
            for (int k = 0; k <= num_slots; ++k)
            {
                offset[k] = k * np;
            }
            points.assign(size_t(num_slots) * np * stride, 0.0);
#pragma omp parallel for schedule(static)
            for (int k = 0; k < num_slots; ++k)
            {
                const CellGeo<Tri3> geometry = cell_geo<Tri3>(mesh, space.cells[k]);
                const LocalBasis basis = local_basis(space, k);
                BasisAt values;
                for (int q = 0; q < np; ++q)
                {
                    const PointGeo point = geometry.eval(rule.x[q]);
                    eval_basis<Tri3>(basis, rule.x[q], point, values);
                    double* p = points.data() + (size_t(k) * np + q) * stride;
                    for (int c = 0; c < 3; ++c)
                    {
                        p[c] = point.x[c];
                        p[3 + c] = point.n[c];
                    }
                    p[6] = rule.w[q] * point.J;
                    for (int i = 0; i < nl; ++i)
                    {
                        p[7 + i] = values.val[i];
                        for (int c = 0; c < 3; ++c)
                        {
                            p[7 + nl + 3 * i + c] = values.vec[i][c];
                        }
                        p[7 + 4 * nl + i] = values.div[i];
                    }
                }
                if (rule_index == 0)
                {
                    // affine data of the triangle and its basis functions (touching pairs):
                    // sample at the reference vertices, f(xi) = f(0) + xi_0 (f(e0) - f(0)) + ...
                    double* cell = table.cells.data() + size_t(k) * table.cell_stride();
                    const Vec2 corners[3] = {vec2(0, 0), vec2(1, 0), vec2(0, 1)};
                    PointGeo at[3];
                    BasisAt basis_at[3];
                    for (int v = 0; v < 3; ++v)
                    {
                        at[v] = geometry.eval(corners[v]);
                        eval_basis<Tri3>(basis, corners[v], at[v], basis_at[v]);
                    }
                    for (int c = 0; c < 3; ++c)
                    {
                        cell[c] = at[0].x[c];
                        cell[3 + c] = at[1].x[c] - at[0].x[c];
                        cell[6 + c] = at[2].x[c] - at[0].x[c];
                        cell[9 + c] = at[0].n[c];
                    }
                    cell[12] = at[0].J;
                    for (int i = 0; i < nl; ++i)
                    {
                        double* f = cell + 13 + 13 * i;
                        f[0] = basis_at[0].val[i];
                        f[1] = basis_at[1].val[i] - basis_at[0].val[i];
                        f[2] = basis_at[2].val[i] - basis_at[0].val[i];
                        for (int c = 0; c < 3; ++c)
                        {
                            f[3 + c] = basis_at[0].vec[i][c];
                            f[6 + c] = basis_at[1].vec[i][c] - basis_at[0].vec[i][c];
                            f[9 + c] = basis_at[2].vec[i][c] - basis_at[0].vec[i][c];
                        }
                        f[12] = basis_at[0].div[i];
                    }
                    const auto& cell_nodes = mesh.cells[space.cells[k]];
                    for (int v = 0; v < 3; ++v)
                    {
                        table.nodes[3 * size_t(k) + v] = cell_nodes[v];
                    }
                    const Vec3 c = geometry.center();
                    table.center[3 * size_t(k)] = c[0];
                    table.center[3 * size_t(k) + 1] = c[1];
                    table.center[3 * size_t(k) + 2] = c[2];
                    table.diameter[k] = geometry.diameter();
                }
            }
        }
    }

    std::unique_ptr<GpuState> gpu_ = std::make_unique<GpuState>();
    FarCache test_far_, trial_far_;
    bool same_spaces_ = false;
    Form form_;
    SpacePtr test_, trial_;
    QuadOptions quad_;
};

} // namespace mesh_tools::bem

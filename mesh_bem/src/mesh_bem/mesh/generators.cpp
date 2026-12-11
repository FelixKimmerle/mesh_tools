#include "generators.hpp"

#include "proc_bridge.hpp"

#include "core/generators/surface_generators.hpp"

namespace mesh_tools::bem::gen
{

namespace
{
Eigen::Vector3d ev(Vec3 v)
{
    return {v[0], v[1], v[2]};
}
} // namespace

Mesh icosphere(double radius, int level, Vec3 center, int inside, int outside)
{
    return from_mesh64(proc::gen::icosphere(radius, level, ev(center), inside, outside));
}

Mesh octasphere(double radius, int level, Vec3 center, int inside, int outside)
{
    return from_mesh64(proc::gen::octasphere(radius, level, ev(center), inside, outside));
}

Mesh box(Vec3 lo, Vec3 hi, int nx, int ny, int nz, bool triangles, int inside, int outside)
{
    return from_mesh64(proc::gen::box(ev(lo), ev(hi), nx, ny, nz, triangles, inside, outside));
}

Mesh cubesphere(double radius, int n, bool mixed, Vec3 center, int inside, int outside)
{
    return from_mesh64(proc::gen::cubesphere(radius, n, mixed, ev(center), inside, outside));
}

Mesh torus(double R, double r, int nu, int nv, bool triangles, Vec3 center, int inside, int outside)
{
    return from_mesh64(proc::gen::torus(R, r, nu, nv, triangles, ev(center), inside, outside));
}

Mesh circle(double radius, int n, Vec3 center, int inside, int outside)
{
    return from_mesh64(proc::gen::circle(radius, n, ev(center), inside, outside));
}

Mesh annulus(double r_outer, double r_inner, int n_outer, int n_inner, Vec3 center, int inside, int outside, int hole)
{
    return from_mesh64(proc::gen::annulus(r_outer, r_inner, n_outer, n_inner, ev(center), inside, outside, hole));
}

Mesh rectangle(Vec3 lo, Vec3 hi, int nx, int ny, int inside, int outside)
{
    return from_mesh64(proc::gen::rectangle(ev(lo), ev(hi), nx, ny, inside, outside));
}

} // namespace mesh_tools::bem::gen

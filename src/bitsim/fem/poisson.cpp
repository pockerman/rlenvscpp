// Compiled with hidden visibility, as it uses Eigen's sparse matrices: see bitsim_export.h
#include "bitsim/fem/poisson.h"

#include "bitsim/fem/fe_function.h"
#include "bitsim/fem/q1_element.h"
#include "bitsim/fem/quadrature.h"

#include <Eigen/SparseCholesky>
#include <Eigen/SparseCore>

#include <cmath>
#include <stdexcept>
#include <vector>

namespace bitsim
{
namespace fem
{

namespace
{
constexpr std::array<mesh::Side, 4> SIDES{mesh::Side::X_MIN, mesh::Side::X_MAX, mesh::Side::Y_MIN,
                                          mesh::Side::Y_MAX};

// The corners of an element, as indices into QuadElement::nodes, at the ends of a side
std::array<std::size_t, 2> side_corners(mesh::Side side)
{
    switch (side)
    {
    case mesh::Side::X_MIN:
        return {0, 3};
    case mesh::Side::X_MAX:
        return {1, 2};
    case mesh::Side::Y_MIN:
        return {0, 1};
    case mesh::Side::Y_MAX:
        return {3, 2};
    }
    return {0, 1};
}

std::size_t index_of(mesh::Side side) { return static_cast<std::size_t>(side); }
} // namespace

PoissonProblem::PoissonProblem(const mesh::QuadMesh &mesh) : mesh_(mesh) {}

void PoissonProblem::set_dirichlet(mesh::Side side, Function g)
{
    sides_[index_of(side)] = {true, std::move(g)};
}

void PoissonProblem::set_neumann(mesh::Side side, Function q)
{
    sides_[index_of(side)] = {false, std::move(q)};
}

void PoissonProblem::fix_node(uint_t node, real_t value)
{
    if (node >= mesh_.n_nodes())
    {
        throw std::out_of_range("PoissonProblem::fix_node: the node is not in the mesh");
    }
    for (const auto &h : mesh_.hanging_nodes())
    {
        if (h.node == node)
        {
            throw std::invalid_argument("PoissonProblem::fix_node: the node is hanging");
        }
    }
    fixed_[node] = value;
}

void PoissonProblem::set_quadrature_order(uint_t n)
{
    gauss_legendre(n); // throws for an n out of range
    order_ = n;
}

std::map<uint_t, real_t> PoissonProblem::held_nodes_() const
{
    std::map<uint_t, real_t> held;
    for (uint_t e = 0; e < mesh_.n_elements(); ++e)
    {
        for (const mesh::Side side : SIDES)
        {
            const Condition &condition = sides_[index_of(side)];
            if (!condition.dirichlet || !mesh_.neighbours(e, side).empty())
            {
                continue;
            }
            for (const std::size_t corner : side_corners(side))
            {
                const uint_t node = mesh_.element(e).nodes[corner];
                held[node] = condition.value ? condition.value(mesh_.node(node)) : 0.0;
            }
        }
    }
    for (const auto &[node, value] : fixed_)
    {
        held[node] = value;
    }
    return held;
}

uint_t PoissonProblem::n_unknowns() const
{
    const auto held = held_nodes_();
    uint_t n = mesh_.n_nodes() - static_cast<uint_t>(mesh_.hanging_nodes().size());
    return n - static_cast<uint_t>(held.size());
}

mesh::NodeField<real_t> PoissonProblem::solve() const
{
    const auto constraints = node_constraints(mesh_);
    const auto held = held_nodes_();

    // number the unknowns: the nodes that are neither hanging nor held
    std::vector<bool> hanging(mesh_.n_nodes(), false);
    for (const auto &h : mesh_.hanging_nodes())
    {
        hanging[h.node] = true;
    }
    std::vector<Eigen::Index> unknown(mesh_.n_nodes(), -1);
    Eigen::Index n = 0;
    for (uint_t node = 0; node < mesh_.n_nodes(); ++node)
    {
        if (!hanging[node] && held.count(node) == 0)
        {
            unknown[node] = n++;
        }
    }
    if (n > 0 && held.empty() && !c_)
    {
        throw std::logic_error("PoissonProblem: with no Dirichlet side, no fixed node and no "
                               "reaction, the solution is only fixed up to a constant");
    }

    std::vector<Eigen::Triplet<real_t>> triplets;
    triplets.reserve(static_cast<std::size_t>(mesh_.n_elements()) * 16);
    Eigen::VectorXd rhs = Eigen::VectorXd::Zero(n);
    const auto rule = gauss_legendre_2d(order_);
    const auto line = gauss_legendre(order_);

    for (uint_t e = 0; e < mesh_.n_elements(); ++e)
    {
        const auto b = mesh_.bounds(e);
        const real_t w = b[1][0] - b[0][0];
        const real_t h = b[1][1] - b[0][1];
        const real_t jacobian = 0.25 * w * h;
        const real_t sx = 2.0 / w;
        const real_t sy = 2.0 / h;

        std::array<std::array<real_t, 4>, 4> ke{};
        std::array<real_t, 4> fe{};
        for (const auto &q : rule)
        {
            const Point p{b[0][0] + 0.5 * (1.0 + q.x[0]) * w, b[0][1] + 0.5 * (1.0 + q.x[1]) * h};
            const auto shape = q1::values(q.x[0], q.x[1]);
            const auto grad = q1::reference_gradients(q.x[0], q.x[1]);
            const real_t k = k_ ? k_(p) : 1.0;
            const real_t c = c_ ? c_(p) : 0.0;
            const real_t f = f_ ? f_(p) : 0.0;
            const real_t dv = q.weight * jacobian;
            for (std::size_t i = 0; i < 4; ++i)
            {
                for (std::size_t j = 0; j < 4; ++j)
                {
                    const real_t grads =
                        grad[i][0] * grad[j][0] * sx * sx + grad[i][1] * grad[j][1] * sy * sy;
                    ke[i][j] += dv * (k * grads + c * shape[i] * shape[j]);
                }
                fe[i] += dv * f * shape[i];
            }
        }

        // the flux through the sides on a Neumann boundary
        for (const mesh::Side side : SIDES)
        {
            const Condition &condition = sides_[index_of(side)];
            if (condition.dirichlet || !condition.value || !mesh_.neighbours(e, side).empty())
            {
                continue;
            }
            const auto corners = side_corners(side);
            const Point &pa = mesh_.node(mesh_.element(e).nodes[corners[0]]);
            const Point &pb = mesh_.node(mesh_.element(e).nodes[corners[1]]);
            const real_t length = std::hypot(pb[0] - pa[0], pb[1] - pa[1]);
            for (const auto &q : line)
            {
                const real_t t = 0.5 * (1.0 + q.x);
                const Point p{pa[0] + t * (pb[0] - pa[0]), pa[1] + t * (pb[1] - pa[1])};
                const real_t flux = q.weight * 0.5 * length * condition.value(p);
                fe[corners[0]] += flux * (1.0 - t);
                fe[corners[1]] += flux * t;
            }
        }

        // scatter, expanding each node into the nodes its constraint makes it of
        const auto &nodes = mesh_.element(e).nodes;
        for (std::size_t i = 0; i < 4; ++i)
        {
            for (const ConstraintTerm &ti : constraints[nodes[i]])
            {
                const Eigen::Index row = unknown[ti.node];
                if (row < 0)
                {
                    continue; // a held node has no equation
                }
                rhs[row] += ti.weight * fe[i];
                for (std::size_t j = 0; j < 4; ++j)
                {
                    for (const ConstraintTerm &tj : constraints[nodes[j]])
                    {
                        const real_t a = ti.weight * tj.weight * ke[i][j];
                        const Eigen::Index col = unknown[tj.node];
                        if (col >= 0)
                        {
                            triplets.emplace_back(row, col, a);
                        }
                        else
                        {
                            rhs[row] -= a * held.at(tj.node);
                        }
                    }
                }
            }
        }
    }

    Eigen::VectorXd x;
    if (n > 0)
    {
        Eigen::SparseMatrix<real_t> matrix(n, n);
        matrix.setFromTriplets(triplets.begin(), triplets.end());
        // Cholesky: fails, as it should, for a matrix that is not positive definite
        Eigen::SimplicialLLT<Eigen::SparseMatrix<real_t>> cholesky(matrix);
        if (cholesky.info() != Eigen::Success)
        {
            throw std::runtime_error("PoissonProblem: the matrix is not positive definite; "
                                     "is k positive and c not negative?");
        }
        x = cholesky.solve(rhs);
        if (cholesky.info() != Eigen::Success || !x.allFinite())
        {
            throw std::runtime_error("PoissonProblem: the solve failed");
        }
    }

    mesh::NodeField<real_t> values(mesh_, 0.0);
    for (uint_t node = 0; node < mesh_.n_nodes(); ++node)
    {
        if (unknown[node] >= 0)
        {
            values[node] = x[unknown[node]];
        }
    }
    for (const auto &[node, value] : held)
    {
        values[node] = value;
    }
    apply_constraints(mesh_, values);
    return values;
}

} // namespace fem
} // namespace bitsim

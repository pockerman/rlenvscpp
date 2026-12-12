#ifndef BITSIM_PLANNING_GRAPH_SEARCH_H
#define BITSIM_PLANNING_GRAPH_SEARCH_H

#include "bitsim/bitsim_types.h"

#include <algorithm>
#include <functional>
#include <queue>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace bitsim
{
namespace planning
{

///
/// @ingroup bitsim_planning
/// @brief What a search found
///
template <typename Node> struct SearchResult
{
    bool found{false};      ///< whether the goal was reached
    std::vector<Node> path; ///< from the start to the goal, both included; empty if not found
    real_t cost{0.0};       ///< the cost of the path
    uint_t n_expanded{0};   ///< how many nodes the search took off its open list
};

namespace detail
{
// The path from start to goal, following parent back from the goal
template <typename Node>
std::vector<Node> trace(const std::unordered_map<Node, Node> &parent, const Node &start,
                        const Node &goal)
{
    std::vector<Node> path;
    for (Node n = goal;; n = parent.at(n))
    {
        path.push_back(n);
        if (n == start)
        {
            break;
        }
    }
    std::reverse(path.begin(), path.end());
    return path;
}

// An entry of the open list of a best-first search
template <typename Node> struct Open
{
    real_t f;
    real_t g;
    Node node;
    bool operator>(const Open &other) const { return f > other.f; }
};

template <typename Node>
using OpenList = std::priority_queue<Open<Node>, std::vector<Open<Node>>, std::greater<Open<Node>>>;
} // namespace detail

/**
 * @ingroup bitsim_planning
 * @brief A* search from start to goal, on any graph.
 *
 * The search keeps a list of open nodes ordered by \f$f(n) = g(n) + w\,h(n)\f$: the cost
 * \f$g\f$ of the best path to n found so far, plus the weighted heuristic \f$h\f$, a guess of
 * the cost from n to the goal. It expands the node with the smallest f, until that is the goal.
 * With an admissible heuristic, one that never guesses too high, and w = 1 the path found is a
 * shortest one. With w = 0 the search is Dijkstra's algorithm, which expands more nodes; with
 * w > 1 it expands fewer, but the path may be longer.
 *
 * @param start Where to start
 * @param goal Where to go
 * @param neighbours neighbours(n) gives the nodes next to n, as a container of Node
 * @param cost cost(a, b) is the cost of the move from a to b, which are neighbours
 * @param heuristic heuristic(n, goal) guesses the cost from n to the goal
 * @param weight The weight w of the heuristic
 *
 * Node needs ==, and std::hash<Node>. a_star_grid() and a_star_mesh() search the two kinds of map.
 */
template <typename Node, typename Neighbours, typename Cost, typename Heuristic>
SearchResult<Node> a_star(const Node &start, const Node &goal, Neighbours neighbours, Cost cost,
                          Heuristic heuristic, real_t weight = 1.0)
{
    detail::OpenList<Node> open;
    std::unordered_map<Node, real_t> best_g;
    std::unordered_map<Node, Node> came_from;

    SearchResult<Node> result;
    best_g[start] = 0.0;
    came_from.insert_or_assign(start, start);
    open.push({weight * heuristic(start, goal), 0.0, start});

    while (!open.empty())
    {
        const auto current = open.top();
        open.pop();

        // A node can be on the list more than once, with the costs of the paths found to it.
        // Only the cheapest counts
        if (current.g > best_g[current.node])
        {
            continue;
        }
        ++result.n_expanded;

        if (current.node == goal)
        {
            result.found = true;
            result.cost = current.g;
            result.path = detail::trace(came_from, start, goal);
            return result;
        }

        for (const Node &next : neighbours(current.node))
        {
            const real_t g = current.g + cost(current.node, next);
            const auto known = best_g.find(next);
            if (known == best_g.end() || g < known->second)
            {
                best_g[next] = g;
                came_from.insert_or_assign(next, current.node);
                open.push({g + weight * heuristic(next, goal), g, next});
            }
        }
    }
    return result;
}

/**
 * @ingroup bitsim_planning
 * @brief Breadth-first search from start to goal, on any graph.
 *
 * Explores outward from the start in rings of equal move count, so the path it finds has the
 * fewest moves to the goal, whatever they cost. SearchResult::cost is the cost of that path, the
 * sum of cost(a, b) over its moves, to compare it with the other searches.
 *
 * @param start Where to start
 * @param goal Where to go
 * @param neighbours neighbours(n) gives the nodes next to n, as a container of Node
 * @param cost cost(a, b) is the cost of the move from a to b; it does not steer the search
 *
 * Node needs ==, and std::hash<Node>. bfs_grid() and bfs_mesh() search the two kinds of map.
 */
template <typename Node, typename Neighbours, typename Cost>
SearchResult<Node> bfs(const Node &start, const Node &goal, Neighbours neighbours, Cost cost)
{
    std::queue<Node> frontier;
    std::unordered_map<Node, Node> came_from;
    frontier.push(start);
    came_from.insert_or_assign(start, start);

    SearchResult<Node> result;
    while (!frontier.empty())
    {
        const Node current = frontier.front();
        frontier.pop();
        ++result.n_expanded;

        if (current == goal)
        {
            result.found = true;
            result.path = detail::trace(came_from, start, goal);
            for (std::size_t i = 1; i < result.path.size(); ++i)
            {
                result.cost += cost(result.path[i - 1], result.path[i]);
            }
            return result;
        }

        for (const Node &next : neighbours(current))
        {
            if (came_from.find(next) == came_from.end())
            {
                came_from.insert_or_assign(next, current);
                frontier.push(next);
            }
        }
    }
    return result;
}

/**
 * @ingroup bitsim_planning
 * @brief Theta*: any-angle search from start to goal, on any graph whose nodes are places.
 *
 * Like A*, but each time it reaches a node it checks whether that node is in line of sight of the
 * parent of the node it came from. If it is, the node's parent is set to that grandparent, so the
 * path takes a straight shortcut at any angle instead of following the graph. The path returned
 * is the nodes it turns at, with a clear straight segment between each pair.
 *
 * @param start Where to start
 * @param goal Where to go
 * @param neighbours neighbours(n) gives the nodes next to n, as a container of Node
 * @param cost cost(a, b) is the cost of the straight move from a to b, for any two nodes in sight
 * of each other, such as the distance between them
 * @param heuristic heuristic(n, goal) guesses the cost from n to the goal, without guessing too
 * high
 * @param line_of_sight line_of_sight(a, b) is whether the straight move from a to b is clear
 *
 * Node needs ==, and std::hash<Node>. theta_star_grid() and theta_star_mesh() search the two
 * kinds of map.
 */
template <typename Node, typename Neighbours, typename Cost, typename Heuristic,
          typename LineOfSight>
SearchResult<Node> theta_star(const Node &start, const Node &goal, Neighbours neighbours, Cost cost,
                              Heuristic heuristic, LineOfSight line_of_sight)
{
    detail::OpenList<Node> open;
    std::unordered_map<Node, real_t> g;
    std::unordered_map<Node, Node> parent;
    std::unordered_set<Node> closed;

    SearchResult<Node> result;
    g[start] = 0.0;
    parent.insert_or_assign(start, start);
    open.push({heuristic(start, goal), 0.0, start});

    while (!open.empty())
    {
        const auto current = open.top();
        open.pop();
        if (closed.count(current.node) || current.g > g[current.node])
        {
            continue;
        }
        closed.insert(current.node);
        ++result.n_expanded;

        if (current.node == goal)
        {
            result.found = true;
            result.cost = current.g;
            result.path = detail::trace(parent, start, goal);
            return result;
        }

        const Node grandparent = parent.at(current.node);
        for (const Node &next : neighbours(current.node))
        {
            if (closed.count(next))
            {
                continue;
            }
            // straight from the grandparent if it is in sight, else from this node
            const Node from = line_of_sight(grandparent, next) ? grandparent : current.node;
            const real_t tentative = g.at(from) + cost(from, next);
            const auto known = g.find(next);
            if (known == g.end() || tentative < known->second)
            {
                g[next] = tentative;
                parent.insert_or_assign(next, from);
                open.push({tentative + heuristic(next, goal), tentative, next});
            }
        }
    }
    return result;
}

} // namespace planning
} // namespace bitsim

#endif // BITSIM_PLANNING_GRAPH_SEARCH_H

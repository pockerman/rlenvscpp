// Helpers shared by the files of the Python module
#ifndef BITSIM_PYTHON_COMMON_H
#define BITSIM_PYTHON_COMMON_H

#include "bitsim/bitsim_types.h"
#include "bitsim/dynamics/system_state.h"
#include "bitsim/geometry/geom_point.h"

#include <pybind11/eigen.h>
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include <any>
#include <array>
#include <map>
#include <sstream>
#include <string>

// A geometry::GeomPoint crosses to Python as a list of its coordinates, as a std::array does, and
// is made from any sequence of as many numbers
namespace pybind11::detail
{
template <int spacedim, typename T> struct type_caster<bitsim::geometry::GeomPoint<spacedim, T>>
{
    using Point = bitsim::geometry::GeomPoint<spacedim, T>;
    using Array = std::array<T, spacedim>;

    PYBIND11_TYPE_CASTER(Point, const_name("list[float]"));

    bool load(handle source, bool convert)
    {
        make_caster<Array> coordinates;
        if (!coordinates.load(source, convert))
        {
            return false;
        }
        value = Point(cast_op<Array &&>(std::move(coordinates)));
        return true;
    }

    static handle cast(const Point &point, return_value_policy policy, handle parent)
    {
        return make_caster<Array>::cast(point.coordinates(), policy, parent);
    }
};
} // namespace pybind11::detail

namespace bitsim::python
{
namespace py = pybind11;

void bind_dynamics(py::module_ m);
void bind_control(py::module_ m);
void bind_estimation(py::module_ m);
void bind_planning(py::module_ m);
void bind_trajectory(py::module_ m);
void bind_actuators(py::module_ m);
void bind_random(py::module_ m);
void bind_geometry(py::module_ m);
void bind_sensors(py::module_ m);
void bind_mesh(py::module_ m);
void bind_fem(py::module_ m);

/// A SysState as a dict, name -> value, in the order of the state
template <int dim> py::dict to_dict(const dynamics::SysState<dim> &state)
{
    py::dict d;
    const auto names = state.get_names();
    for (uint_t i = 0; i < static_cast<uint_t>(dim); ++i)
    {
        d[py::str(std::string(names[i]))] = state[i];
    }
    return d;
}

/// A SysState from a dict with all of its names, or from a sequence in the order of names
template <int dim>
dynamics::SysState<dim> to_state(const py::object &values,
                                 const std::array<std::string, dim> &names)
{
    std::array<std::pair<std::string, real_t>, dim> pairs;
    if (py::isinstance<py::dict>(values))
    {
        const auto d = values.cast<py::dict>();
        for (uint_t i = 0; i < static_cast<uint_t>(dim); ++i)
        {
            pairs[i] = {names[i], d.contains(names[i]) ? d[py::str(names[i])].cast<real_t>() : 0.0};
        }
        for (const auto &item : d)
        {
            const auto key = item.first.cast<std::string>();
            if (std::find(names.begin(), names.end(), key) == names.end())
            {
                throw py::key_error("not a state variable: " + key);
            }
        }
    }
    else
    {
        const auto v = values.cast<std::vector<real_t>>();
        if (v.size() != static_cast<std::size_t>(dim))
        {
            throw py::value_error("the state has " + std::to_string(dim) + " values, not " +
                                  std::to_string(v.size()));
        }
        for (uint_t i = 0; i < static_cast<uint_t>(dim); ++i)
        {
            pairs[i] = {names[i], v[i]};
        }
    }
    return dynamics::SysState<dim>(std::move(pairs));
}

/// Keyword arguments as the std::map<std::string, std::any> input of the older motion models:
/// numbers become real_t, pairs become std::array<real_t, 2>
inline std::map<std::string, std::any> to_any_map(const py::dict &kwargs)
{
    std::map<std::string, std::any> input;
    for (const auto &item : kwargs)
    {
        const auto key = item.first.cast<std::string>();
        if (py::isinstance<py::float_>(item.second) || py::isinstance<py::int_>(item.second))
        {
            input[key] = item.second.cast<real_t>();
        }
        else
        {
            input[key] = item.second.cast<std::array<real_t, 2>>();
        }
    }
    return input;
}

/// repr() of a struct from its fields
template <typename T>
std::string fields_repr(const char *name, const T &obj,
                        const std::vector<std::pair<const char *, real_t T::*>> &fields)
{
    std::ostringstream out;
    out << name << "(";
    for (std::size_t i = 0; i < fields.size(); ++i)
    {
        out << (i ? ", " : "") << fields[i].first << "=" << obj.*(fields[i].second);
    }
    out << ")";
    return out.str();
}

} // namespace bitsim::python

#endif

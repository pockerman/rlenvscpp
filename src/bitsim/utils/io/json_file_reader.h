#ifndef BITSIM_UTILS_IO_JSON_FILE_READER_H
#define BITSIM_UTILS_IO_JSON_FILE_READER_H

#include "bitsim/extern/nlohmann/json/json.hpp"
#include "bitsim/utils/io/file_reader_base.h"
#include <filesystem>
#include <optional>
#include <stdexcept>
#include <string>

namespace bitsim
{
namespace utils::io
{
/**
 * @todo write docs
 */
class JSONFileReader final : public FileReaderBase
{

  public:
    using json = nlohmann::json;

    /**
     * Constructor
     * @param filename
     */
    JSONFileReader(const std::string &filename);

    /// Read the JSON file from the given filename
    /// @param filename The std::filesystem::path to read the file from
    JSONFileReader(const std::filesystem::path &filename);

    /**
     * @brief Attempts to open the file for reading
     */
    virtual void open() override final;

    /**
     * @brief Get the value specified by the label
     */
    template <typename T> T get_value(const std::string &label) const;

    /**
     * Returns the object at the specified label.
     * T should be constructed using T(json data) and should
     * be copy constructible
     * @param label
     * @return
     */
    template <typename T> T at(const std::string &label) const;

    /**
     * @param label The label to get the data
     * @return Read reference to the underlying json structure that holds the data for the
     * given label
     */
    const json &get(const std::string &label) const { return data_.at(label); };

    /// @brief The value at the label, which must be positive
    /// @throws std::invalid_argument if it is not
    template <typename T> T get_positive(const std::string &label) const;

    /// @brief The value at the label, which must not be negative
    /// @throws std::invalid_argument if it is
    template <typename T> T get_not_negative(const std::string &label) const;

    /// @brief The value at the label, or none if the file has no such label
    template <typename T> std::optional<T> get_optional(const std::string &label) const;

  private:
    json data_;
};

/// @brief The value of key in a JSON object, which must be positive
/// @throws std::invalid_argument if it is not, naming the key
template <typename T> T get_positive(const nlohmann::json &object, const std::string &key);

/// @brief The value of key in a JSON object, which must not be negative
/// @throws std::invalid_argument if it is, naming the key
template <typename T> T get_not_negative(const nlohmann::json &object, const std::string &key);

/// @brief The value of key in a JSON object, or none if the object has no such key, so that a
/// caller can tell a value left out from one given: `get_optional<real_t>(task, "period")
/// .value_or(default_period)`
/// @throws nlohmann::json::exception for a value of the wrong kind
template <typename T>
std::optional<T> get_optional(const nlohmann::json &object, const std::string &key);

template <typename T>
std::optional<T> get_optional(const nlohmann::json &object, const std::string &key)
{
    if (!object.contains(key))
    {
        return std::nullopt;
    }
    return object.at(key).get<T>();
}

template <typename T> T get_positive(const nlohmann::json &object, const std::string &key)
{
    const auto value = object.at(key).get<T>();
    if (!(value > T{0}))
    {
        throw std::invalid_argument("JSON: " + key + " must be positive");
    }
    return value;
}

template <typename T> T get_not_negative(const nlohmann::json &object, const std::string &key)
{
    const auto value = object.at(key).get<T>();
    if (value < T{0})
    {
        throw std::invalid_argument("JSON: " + key + " must not be negative");
    }
    return value;
}

template <typename T> T JSONFileReader::get_positive(const std::string &label) const
{
    return io::get_positive<T>(data_, label);
}

template <typename T> T JSONFileReader::get_not_negative(const std::string &label) const
{
    return io::get_not_negative<T>(data_, label);
}

template <typename T> std::optional<T> JSONFileReader::get_optional(const std::string &label) const
{
    return io::get_optional<T>(data_, label);
}

template <typename T> T JSONFileReader::get_value(const std::string &label) const
{
    if (!this->is_open())
    {
        throw std::logic_error("JSON file is not open. Have you called open()?");
    }
    return data_[label].template get<T>();
}

template <typename T> T JSONFileReader::at(const std::string &label) const
{
    if (!this->is_open())
    {
        throw std::logic_error("JSON file is not open. Have you called open()?");
    }

    auto data = data_.at(label);
    return T(data);
}

} // namespace utils::io
} // namespace bitsim
#endif // BITSIM_UTILS_IO_JSON_FILE_READER_H

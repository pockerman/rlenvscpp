// The checked reads of utils::io: get_positive and get_not_negative, on a JSON object and through
// a JSONFileReader.
#include "bitsim/bitsim_types.h"
#include "bitsim/utils/io/json_file_reader.h"

#include <gtest/gtest.h>

#include <filesystem>
#include <fstream>
#include <optional>
#include <stdexcept>

namespace
{

using bitsim::int_t;
using bitsim::real_t;
using bitsim::uint_t;
using bitsim::utils::io::get_not_negative;
using bitsim::utils::io::get_optional;
using bitsim::utils::io::get_positive;
using bitsim::utils::io::JSONFileReader;
using json = nlohmann::json;

const auto OBJECT = json::parse(R"({"period": 0.05, "zero": 0.0, "negative": -1.5, "depth": 3})");

TEST(JSONCheckedReads, PositiveValueIsReturned)
{
    EXPECT_DOUBLE_EQ(get_positive<real_t>(OBJECT, "period"), 0.05);
    EXPECT_EQ(get_positive<uint_t>(OBJECT, "depth"), 3u);
}

TEST(JSONCheckedReads, ZeroAndNegativeAreNotPositive)
{
    EXPECT_THROW(get_positive<real_t>(OBJECT, "zero"), std::invalid_argument);
    EXPECT_THROW(get_positive<real_t>(OBJECT, "negative"), std::invalid_argument);
}

TEST(JSONCheckedReads, ZeroIsNotNegative)
{
    EXPECT_DOUBLE_EQ(get_not_negative<real_t>(OBJECT, "zero"), 0.0);
    EXPECT_DOUBLE_EQ(get_not_negative<real_t>(OBJECT, "period"), 0.05);
    EXPECT_THROW(get_not_negative<int_t>(OBJECT, "negative"), std::invalid_argument);
}

TEST(JSONCheckedReads, MessageNamesTheKey)
{
    try
    {
        get_positive<real_t>(OBJECT, "negative");
        FAIL() << "no exception";
    }
    catch (const std::invalid_argument &error)
    {
        EXPECT_NE(std::string(error.what()).find("negative"), std::string::npos);
    }
}

TEST(JSONCheckedReads, MissingKeyThrows)
{
    EXPECT_THROW(get_positive<real_t>(OBJECT, "absent"), json::out_of_range);
}

TEST(JSONCheckedReads, AnOptionalValueIsNoneWhenLeftOut)
{
    EXPECT_EQ(get_optional<real_t>(OBJECT, "period"), std::optional<real_t>(0.05));
    EXPECT_FALSE(get_optional<real_t>(OBJECT, "absent").has_value());
    EXPECT_DOUBLE_EQ(get_optional<real_t>(OBJECT, "absent").value_or(0.1), 0.1);
    EXPECT_THROW(get_optional<std::string>(OBJECT, "period"), json::type_error);
}

TEST(JSONCheckedReads, ThroughTheFileReader)
{
    const auto path = std::filesystem::temp_directory_path() / "bitsim_test_json_file_reader.json";
    {
        std::ofstream file(path);
        file << R"({"step": 0.005, "offset": 0.0, "gain": -2.0})";
    }
    JSONFileReader reader(path);
    reader.open();
    EXPECT_DOUBLE_EQ(reader.get_positive<real_t>("step"), 0.005);
    EXPECT_DOUBLE_EQ(reader.get_not_negative<real_t>("offset"), 0.0);
    EXPECT_THROW(reader.get_positive<real_t>("offset"), std::invalid_argument);
    EXPECT_THROW(reader.get_not_negative<real_t>("gain"), std::invalid_argument);
    EXPECT_EQ(reader.get_optional<real_t>("step"), std::optional<real_t>(0.005));
    EXPECT_FALSE(reader.get_optional<real_t>("absent").has_value());
    reader.close();
    std::filesystem::remove(path);
}

} // namespace

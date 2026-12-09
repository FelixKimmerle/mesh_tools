#pragma once
// A minimal JSON reader / writer for configuration files and result summaries
// (objects, arrays, strings, numbers, booleans, null). No dependencies, ~200 lines.
#include <map>
#include <memory>
#include <string>
#include <vector>

namespace mesh_tools::bem::json
{

struct Value
{
    enum class Type
    {
        Null,
        Bool,
        Number,
        String,
        Array,
        Object
    } type = Type::Null;
    bool boolean = false;
    double number = 0;
    std::string string;
    std::vector<Value> array;
    std::vector<std::pair<std::string, Value>> object; // keeps the order of the file

    const Value* find(const std::string& key) const;
    std::string to_text() const; // scalars as text (for the CLI key = value view)
};

Value parse(const std::string& text);
Value parse_file(const std::string& path);

// a small writer for result summaries
class Writer
{
  public:
    Writer& begin_object();
    Writer& end_object();
    Writer& begin_array(const std::string& key = "");
    Writer& end_array();
    Writer& key(const std::string& k);
    Writer& value(double v);
    Writer& value(const std::string& v);
    Writer& value(bool v);
    Writer& raw(const std::string& json); // already serialised JSON
    template <class V> Writer& field(const std::string& k, const V& v)
    {
        key(k);
        return value(v);
    }
    Writer& field(const std::string& k, const char* v)
    {
        key(k);
        return value(std::string(v));
    }
    std::string str() const
    {
        return out_;
    }

  private:
    void separator();
    std::string out_;
    std::vector<bool> first_{true};
    bool after_key_ = false;
};

} // namespace mesh_tools::bem::json

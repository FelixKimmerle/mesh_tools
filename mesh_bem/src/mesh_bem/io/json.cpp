#include "json.hpp"

#include <mesh_bem/core/types.hpp>

#include <cstdio>
#include <fstream>
#include <sstream>

namespace mesh_tools::bem::json
{

const Value* Value::find(const std::string& key) const
{
    for (const auto& [k, v] : object)
    {
        if (k == key)
        {
            return &v;
        }
    }
    return nullptr;
}

std::string Value::to_text() const
{
    switch (type)
    {
    case Type::Null:
        return "";
    case Type::Bool:
        return boolean ? "true" : "false";
    case Type::Number: {
        char buf[64];
        std::snprintf(buf, sizeof buf, "%.17g", number);
        return buf;
    }
    case Type::String:
        return string;
    default:
        throw Error("json: array / object cannot be used as a scalar option");
    }
}

namespace
{
struct Parser
{
    const std::string& s;
    size_t i = 0;

    void skip()
    {
        while (i < s.size() && (s[i] == ' ' || s[i] == '\n' || s[i] == '\t' || s[i] == '\r'))
        {
            ++i;
        }
    }
    [[noreturn]] void fail(const std::string& what) const
    {
        throw Error("json: " + what + " at offset " + std::to_string(i));
    }
    char peek()
    {
        skip();
        if (i >= s.size())
        {
            fail("unexpected end");
        }
        return s[i];
    }
    void expect(char c)
    {
        if (peek() != c)
        {
            fail(std::string("expected '") + c + "'");
        }
        ++i;
    }
    std::string parse_string()
    {
        expect('"');
        std::string r;
        while (i < s.size() && s[i] != '"')
        {
            if (s[i] == '\\' && i + 1 < s.size())
            {
                ++i;
                const char e = s[i];
                r += e == 'n' ? '\n' : e == 't' ? '\t' : e;
            }
            else
            {
                r += s[i];
            }
            ++i;
        }
        expect('"');
        return r;
    }
    Value parse_value()
    {
        Value v;
        const char c = peek();
        if (c == '{')
        {
            ++i;
            v.type = Value::Type::Object;
            if (peek() == '}')
            {
                ++i;
                return v;
            }
            while (true)
            {
                std::string k = parse_string();
                expect(':');
                v.object.emplace_back(std::move(k), parse_value());
                if (peek() == ',')
                {
                    ++i;
                    continue;
                }
                expect('}');
                return v;
            }
        }
        if (c == '[')
        {
            ++i;
            v.type = Value::Type::Array;
            if (peek() == ']')
            {
                ++i;
                return v;
            }
            while (true)
            {
                v.array.push_back(parse_value());
                if (peek() == ',')
                {
                    ++i;
                    continue;
                }
                expect(']');
                return v;
            }
        }
        if (c == '"')
        {
            v.type = Value::Type::String;
            v.string = parse_string();
            return v;
        }
        if (s.compare(i, 4, "true") == 0)
        {
            i += 4;
            v.type = Value::Type::Bool;
            v.boolean = true;
            return v;
        }
        if (s.compare(i, 5, "false") == 0)
        {
            i += 5;
            v.type = Value::Type::Bool;
            return v;
        }
        if (s.compare(i, 4, "null") == 0)
        {
            i += 4;
            return v;
        }
        size_t used = 0;
        try
        {
            v.number = std::stod(s.substr(i), &used);
        }
        catch (...)
        {
            fail("invalid value");
        }
        i += used;
        v.type = Value::Type::Number;
        return v;
    }
};
} // namespace

Value parse(const std::string& text)
{
    Parser p{text};
    Value v = p.parse_value();
    p.skip();
    if (p.i != text.size())
    {
        p.fail("trailing characters");
    }
    return v;
}

Value parse_file(const std::string& path)
{
    std::ifstream f(path);
    MESH_BEM_CHECK(f.good(), "cannot open " + path);
    std::stringstream ss;
    ss << f.rdbuf();
    return parse(ss.str());
}

void Writer::separator()
{
    if (after_key_)
    {
        after_key_ = false;
        return;
    }
    if (!first_.back())
    {
        out_ += ", ";
    }
    first_.back() = false;
}

Writer& Writer::begin_object()
{
    separator();
    out_ += "{";
    first_.push_back(true);
    return *this;
}
Writer& Writer::end_object()
{
    out_ += "}";
    first_.pop_back();
    return *this;
}
Writer& Writer::begin_array(const std::string& k)
{
    if (!k.empty())
    {
        key(k);
    }
    separator();
    out_ += "[";
    first_.push_back(true);
    return *this;
}
Writer& Writer::end_array()
{
    out_ += "]";
    first_.pop_back();
    return *this;
}
Writer& Writer::key(const std::string& k)
{
    separator();
    out_ += "\"" + k + "\": ";
    after_key_ = true;
    return *this;
}
Writer& Writer::value(double v)
{
    separator();
    char buf[64];
    std::snprintf(buf, sizeof buf, "%.12g", v);
    out_ += buf;
    return *this;
}
Writer& Writer::value(const std::string& v)
{
    separator();
    out_ += "\"";
    for (char c : v)
    {
        if (c == '"' || c == '\\')
        {
            out_ += '\\';
        }
        out_ += c;
    }
    out_ += "\"";
    return *this;
}
Writer& Writer::value(bool v)
{
    separator();
    out_ += v ? "true" : "false";
    return *this;
}
Writer& Writer::raw(const std::string& j)
{
    separator();
    out_ += j;
    return *this;
}

} // namespace mesh_tools::bem::json

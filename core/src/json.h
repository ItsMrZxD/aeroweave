// Minimal JSON reader (no outside libraries).
#ifndef AW_JSON_H
#define AW_JSON_H

#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

namespace aw {
namespace json {

enum class Type { Null, Bool, Number, String, Array, Object };

struct Value {
    Type                     type = Type::Null;
    bool                     boolean = false;
    double                   number = 0.0;
    std::string              string;
    std::vector<std::string> keys;   // object only: keys[i] names items[i], file order
    std::vector<Value>       items;  // array elements or object values

    // Object member by name, or nullptr if missing (or not an object).
    const Value* find(std::string_view key) const;
};

// Message looks like "json: line 3, column 7: expected ':'".
class Error : public std::runtime_error {
public:
    using std::runtime_error::runtime_error;
};

// Parses one complete JSON document. Throws Error.
Value parse(std::string_view text);

}  // namespace json
}  // namespace aw

#endif  // AW_JSON_H

// Recursive-descent JSON parser.
#include "json.h"

#include <charconv>
#include <cstdint>
#include <system_error>
#include <unordered_set>
#include <utility>

namespace aw {
namespace json {

const Value* Value::find(std::string_view key) const {
    for (size_t i = 0; i < keys.size(); ++i) {
        if (keys[i] == key) return &items[i];
    }
    return nullptr;
}

namespace {

// Deeper nesting than this is refused, so bad input cannot overflow the stack.
const int kMaxDepth = 128;

class Parser {
public:
    explicit Parser(std::string_view text) : text_(text) {}

    Value document() {
        if (text_.substr(0, 3) == "\xEF\xBB\xBF") pos_ = 3;  // UTF-8 byte order mark
        skip_space();
        Value v = value(0);
        skip_space();
        if (pos_ < text_.size()) fail("unexpected text after the value");
        return v;
    }

private:
    std::string_view text_;
    size_t           pos_ = 0;

    [[noreturn]] void fail(const std::string& what) const {
        int line = 1;
        int column = 1;
        for (size_t i = 0; i < pos_ && i < text_.size(); ++i) {
            if (text_[i] == '\n') {
                ++line;
                column = 1;
            } else {
                ++column;
            }
        }
        throw Error("json: line " + std::to_string(line) + ", column " +
                    std::to_string(column) + ": " + what);
    }

    // Next character, or '\0' at the end of the text.
    char peek() const { return pos_ < text_.size() ? text_[pos_] : '\0'; }

    void skip_space() {
        while (pos_ < text_.size()) {
            const char c = text_[pos_];
            if (c != ' ' && c != '\t' && c != '\n' && c != '\r') break;
            ++pos_;
        }
    }

    bool consume(char c) {
        if (peek() != c) return false;
        ++pos_;
        return true;
    }

    Value value(int depth) {
        const char c = peek();
        if (c == '{') return object(depth + 1);
        if (c == '[') return array(depth + 1);
        Value v;
        if (c == '"') {
            v.type = Type::String;
            v.string = string();
        } else if (c == '-' || is_digit(c)) {
            v.type = Type::Number;
            v.number = number();
        } else if (word("true")) {
            v.type = Type::Bool;
            v.boolean = true;
        } else if (word("false")) {
            v.type = Type::Bool;
        } else if (!word("null")) {
            fail(pos_ < text_.size() ? "expected a value" : "unexpected end of text");
        }
        return v;
    }

    bool word(std::string_view w) {
        if (text_.substr(pos_, w.size()) != w) return false;
        pos_ += w.size();
        return true;
    }

    Value object(int depth) {
        if (depth > kMaxDepth) fail("nested too deeply");
        ++pos_;  // '{'
        Value v;
        v.type = Type::Object;
        std::unordered_set<std::string> seen;  // lookup only, never iterated
        skip_space();
        if (consume('}')) return v;
        for (;;) {
            skip_space();
            if (peek() != '"') fail("expected a key in double quotes");
            const size_t key_pos = pos_;
            std::string key = string();
            if (!seen.insert(key).second) {
                pos_ = key_pos;
                fail("duplicate key \"" + key + "\"");
            }
            skip_space();
            if (!consume(':')) fail("expected ':'");
            skip_space();
            v.items.push_back(value(depth));
            v.keys.push_back(std::move(key));
            skip_space();
            if (consume('}')) return v;
            if (!consume(',')) fail("expected ',' or '}'");
        }
    }

    Value array(int depth) {
        if (depth > kMaxDepth) fail("nested too deeply");
        ++pos_;  // '['
        Value v;
        v.type = Type::Array;
        skip_space();
        if (consume(']')) return v;
        for (;;) {
            skip_space();
            v.items.push_back(value(depth));
            skip_space();
            if (consume(']')) return v;
            if (!consume(',')) fail("expected ',' or ']'");
        }
    }

    std::string string() {
        ++pos_;  // opening quote
        std::string out;
        for (;;) {
            if (pos_ >= text_.size()) fail("string is not closed");
            const char c = text_[pos_];
            if (c == '"') {
                ++pos_;
                return out;
            }
            if (static_cast<unsigned char>(c) < 0x20) fail("control character in string");
            if (c != '\\') {
                out += c;
                ++pos_;
                continue;
            }
            ++pos_;  // backslash
            const char e = peek();
            switch (e) {
                case '"':  out += '"';  break;
                case '\\': out += '\\'; break;
                case '/':  out += '/';  break;
                case 'b':  out += '\b'; break;
                case 'f':  out += '\f'; break;
                case 'n':  out += '\n'; break;
                case 'r':  out += '\r'; break;
                case 't':  out += '\t'; break;
                case 'u':
                    ++pos_;
                    append_utf8(out, code_point());
                    continue;
                default:
                    fail("bad escape in string");
            }
            ++pos_;
        }
    }

    // After "\u": reads XXXX, plus the second half of a surrogate pair if needed.
    uint32_t code_point() {
        const uint32_t first = hex4();
        if (first >= 0xDC00 && first <= 0xDFFF) fail("unpaired surrogate in \\u escape");
        if (first < 0xD800 || first > 0xDBFF) return first;
        if (!word("\\u")) fail("unpaired surrogate in \\u escape");
        const uint32_t second = hex4();
        if (second < 0xDC00 || second > 0xDFFF) fail("unpaired surrogate in \\u escape");
        return 0x10000 + ((first - 0xD800) << 10) + (second - 0xDC00);
    }

    uint32_t hex4() {
        uint32_t result = 0;
        for (int i = 0; i < 4; ++i) {
            const char c = peek();
            uint32_t digit = 0;
            if (c >= '0' && c <= '9') digit = static_cast<uint32_t>(c - '0');
            else if (c >= 'a' && c <= 'f') digit = static_cast<uint32_t>(c - 'a' + 10);
            else if (c >= 'A' && c <= 'F') digit = static_cast<uint32_t>(c - 'A' + 10);
            else fail("\\u needs four hex digits");
            result = result * 16 + digit;
            ++pos_;
        }
        return result;
    }

    static void append_utf8(std::string& out, uint32_t cp) {
        auto put = [&out](uint32_t byte) { out += static_cast<char>(byte); };
        if (cp < 0x80) {
            put(cp);
        } else if (cp < 0x800) {
            put(0xC0 | (cp >> 6));
            put(0x80 | (cp & 0x3F));
        } else if (cp < 0x10000) {
            put(0xE0 | (cp >> 12));
            put(0x80 | ((cp >> 6) & 0x3F));
            put(0x80 | (cp & 0x3F));
        } else {
            put(0xF0 | (cp >> 18));
            put(0x80 | ((cp >> 12) & 0x3F));
            put(0x80 | ((cp >> 6) & 0x3F));
            put(0x80 | (cp & 0x3F));
        }
    }

    static bool is_digit(char c) { return c >= '0' && c <= '9'; }

    void digits() {
        if (!is_digit(peek())) fail("bad number");
        while (is_digit(peek())) ++pos_;
    }

    double number() {
        const size_t start = pos_;
        // Check the JSON grammar first: from_chars alone accepts more than JSON does.
        consume('-');
        if (consume('0')) {
            if (is_digit(peek())) fail("bad number: leading zero");
        } else {
            digits();
        }
        if (consume('.')) digits();
        if (consume('e') || consume('E')) {
            if (!consume('+')) consume('-');
            digits();
        }
        double result = 0.0;
        const char* first = text_.data() + start;
        const char* last = text_.data() + pos_;
        const std::from_chars_result r = std::from_chars(first, last, result);
        if (r.ec != std::errc() || r.ptr != last) {
            pos_ = start;
            fail("number out of range");
        }
        return result;
    }
};

}  // namespace

Value parse(std::string_view text) { return Parser(text).document(); }

}  // namespace json
}  // namespace aw

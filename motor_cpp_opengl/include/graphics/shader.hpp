#pragma once

#include <glm/glm.hpp>
#include <cstdint>
#include <string>
#include <unordered_map>

namespace unt {

class ShaderProgram {
public:
    ShaderProgram() = default;
    ~ShaderProgram();

    ShaderProgram(const ShaderProgram&) = delete;
    ShaderProgram& operator=(const ShaderProgram&) = delete;

    bool loadFromFiles(const std::string& vertPath, const std::string& fragPath, std::string* errOut = nullptr);
    bool loadFromSource(const std::string& vertSrc, const std::string& fragSrc, std::string* errOut = nullptr);

    void use() const;
    uint32_t id() const { return program_id_; }

    void setBool(const char* name, bool v) const;
    void setInt(const char* name, int v) const;
    void setFloat(const char* name, float v) const;
    void setVec2(const char* name, const glm::vec2& v) const;
    void setVec3(const char* name, const glm::vec3& v) const;
    void setVec4(const char* name, const glm::vec4& v) const;
    void setMat4(const char* name, const glm::mat4& m) const;
    void setMat4Array(const char* firstElemName, const glm::mat4* mats, int count) const;
    void setFloatArray(const char* firstElemName, const float* vals, int count) const;

private:
    uint32_t program_id_ = 0;
    mutable std::unordered_map<std::string, int> uniform_cache_;
    int getLoc(const char* name) const;
};

} // namespace unt

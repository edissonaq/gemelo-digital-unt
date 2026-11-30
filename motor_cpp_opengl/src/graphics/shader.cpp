#include "graphics/shader.hpp"

#include <GL/glew.h>
#include <glm/gtc/type_ptr.hpp>

#include <filesystem>
#include <fstream>
#include <sstream>
#include <vector>

namespace unt {

ShaderProgram::~ShaderProgram() {
    if (program_id_ != 0) {
        glDeleteProgram(program_id_);
        program_id_ = 0;
    }
}

static uint32_t compileStage(uint32_t stageType, const std::string& src, std::string* errOut) {
    uint32_t sh = glCreateShader(stageType);
    const char* cstr = src.c_str();
    glShaderSource(sh, 1, &cstr, nullptr);
    glCompileShader(sh);

    GLint ok = 0;
    glGetShaderiv(sh, GL_COMPILE_STATUS, &ok);
    if (!ok) {
        GLint len = 0;
        glGetShaderiv(sh, GL_INFO_LOG_LENGTH, &len);
        std::vector<char> log(std::max(1, len), '\0');
        glGetShaderInfoLog(sh, len, nullptr, log.data());
        if (errOut) {
            *errOut = std::string(stageType == GL_VERTEX_SHADER ? "[VertexShader] " : "[FragShader] ") + log.data();
        }
        glDeleteShader(sh);
        return 0;
    }
    return sh;
}

bool ShaderProgram::loadFromFiles(const std::string& vertPath, const std::string& fragPath, std::string* errOut) {
    std::ifstream vf(std::filesystem::u8path(vertPath)), ff(std::filesystem::u8path(fragPath));
    if (!vf.is_open() || !ff.is_open()) {
        if (errOut) *errOut = "No se pudieron abrir shaders: " + vertPath + " / " + fragPath;
        return false;
    }
    std::stringstream vs, fs;
    vs << vf.rdbuf();
    fs << ff.rdbuf();
    return loadFromSource(vs.str(), fs.str(), errOut);
}

bool ShaderProgram::loadFromSource(const std::string& vertSrc, const std::string& fragSrc, std::string* errOut) {
    uint32_t vs = compileStage(GL_VERTEX_SHADER, vertSrc, errOut);
    if (!vs) return false;
    uint32_t fs = compileStage(GL_FRAGMENT_SHADER, fragSrc, errOut);
    if (!fs) {
        glDeleteShader(vs);
        return false;
    }

    uint32_t prog = glCreateProgram();
    glAttachShader(prog, vs);
    glAttachShader(prog, fs);
    glLinkProgram(prog);
    glDeleteShader(vs);
    glDeleteShader(fs);

    GLint ok = 0;
    glGetProgramiv(prog, GL_LINK_STATUS, &ok);
    if (!ok) {
        GLint len = 0;
        glGetProgramiv(prog, GL_INFO_LOG_LENGTH, &len);
        std::vector<char> log(std::max(1, len), '\0');
        glGetProgramInfoLog(prog, len, nullptr, log.data());
        if (errOut) *errOut = std::string("[ShaderLink] ") + log.data();
        glDeleteProgram(prog);
        return false;
    }

    if (program_id_ != 0) glDeleteProgram(program_id_);
    program_id_ = prog;
    uniform_cache_.clear();
    return true;
}

void ShaderProgram::use() const {
    glUseProgram(program_id_);
}

int ShaderProgram::getLoc(const char* name) const {
    auto it = uniform_cache_.find(name);
    if (it != uniform_cache_.end()) return it->second;
    int loc = glGetUniformLocation(program_id_, name);
    uniform_cache_[name] = loc;
    return loc;
}

void ShaderProgram::setBool(const char* name, bool v) const {
    int loc = getLoc(name);
    if (loc >= 0) glUniform1i(loc, v ? 1 : 0);
}

void ShaderProgram::setInt(const char* name, int v) const {
    int loc = getLoc(name);
    if (loc >= 0) glUniform1i(loc, v);
}

void ShaderProgram::setFloat(const char* name, float v) const {
    int loc = getLoc(name);
    if (loc >= 0) glUniform1f(loc, v);
}

void ShaderProgram::setVec2(const char* name, const glm::vec2& v) const {
    int loc = getLoc(name);
    if (loc >= 0) glUniform2fv(loc, 1, glm::value_ptr(v));
}

void ShaderProgram::setVec3(const char* name, const glm::vec3& v) const {
    int loc = getLoc(name);
    if (loc >= 0) glUniform3fv(loc, 1, glm::value_ptr(v));
}

void ShaderProgram::setVec4(const char* name, const glm::vec4& v) const {
    int loc = getLoc(name);
    if (loc >= 0) glUniform4fv(loc, 1, glm::value_ptr(v));
}

void ShaderProgram::setMat4(const char* name, const glm::mat4& m) const {
    int loc = getLoc(name);
    if (loc >= 0) glUniformMatrix4fv(loc, 1, GL_FALSE, glm::value_ptr(m));
}

void ShaderProgram::setMat4Array(const char* firstElemName, const glm::mat4* mats, int count) const {
    int loc = getLoc(firstElemName);
    if (loc >= 0 && count > 0) glUniformMatrix4fv(loc, count, GL_FALSE, glm::value_ptr(mats[0]));
}

void ShaderProgram::setFloatArray(const char* firstElemName, const float* vals, int count) const {
    int loc = getLoc(firstElemName);
    if (loc >= 0 && count > 0) glUniform1fv(loc, count, vals);
}

} // namespace unt

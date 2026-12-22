/**
 * @file yaml_config.hpp
 * @author qingyu
 * @brief 通用 YAML 运行时配置加载与原子写回工具（基于 yaml-cpp）
 * @version 1.0
 * @date 2026-12-22
 *
 * @copyright Copyright (c) 2026
 *
 * 设计目标：
 *   1. 各业务线程（云台、底盘、发射机构、IMU）共用同一个加载/写回接口；
 *   2. 读取时字段缺失保持代码默认值不变，不因缺少字段报错；
 *   3. 写回时在已加载的 YAML 节点树上局部更新并原子落盘（.tmp + rename），保留其余手调参数。
 */

#pragma once

#include <cstdio>
#include <fstream>
#include <string>
#include <yaml-cpp/yaml.h>
#include "log.hpp"

namespace init
{

/**
 * @brief 通用 YAML 配置文件读写器
 */
class YamlConfig
{
public:
    static constexpr float kDegToRad = 0.017453292519943295f;

    /**
     * @brief 从文件加载 YAML 到内存节点树
     * @param path YAML 文件路径
     * @return true=加载成功；false=文件不存在或解析失败
     */
    bool Load(const std::string& path)
    {
        try
        {
            std::ifstream fin(path);
            if (!fin.is_open())
            {
                return false;
            }
            root_ = YAML::Load(fin);
            if (!root_.IsMap())
            {
                root_ = YAML::Node(YAML::NodeType::Map);
            }
            return true;
        }
        catch (const std::exception& e)
        {
            DUST_LOG_WRN("yaml: load %s failed (%s)", path.c_str(), e.what());
            return false;
        }
    }

    /**
     * @brief 读取 section.key 标量字段（缺失则保持 out 不变）
     */
    template <typename T>
    bool Read(const char* section, const char* key, T& out) const
    {
        try
        {
            const YAML::Node sec = root_[section];
            if (!sec || !sec.IsMap())
            {
                return false;
            }
            const YAML::Node val = sec[key];
            if (!val || !val.IsDefined() || val.IsNull())
            {
                return false;
            }
            out = val.as<T>();
            return true;
        }
        catch (const std::exception&)
        {
            return false;
        }
    }

    /**
     * @brief 读取角度字段（YAML 存度 → C++ 转弧度）
     */
    bool ReadDegToRad(const char* section, const char* key, float& out_rad) const
    {
        float deg = 0.0f;
        if (!Read(section, key, deg))
        {
            return false;
        }
        out_rad = deg * kDegToRad;
        return true;
    }

    /**
     * @brief 读取长度为 N 的浮点数组（如 4 轮参数、3 轴偏置、LQR 增益）
     */
    template <std::size_t N>
    bool ReadArray(const char* section, const char* key, float (&out)[N]) const
    {
        try
        {
            const YAML::Node sec = root_[section];
            if (!sec || !sec.IsMap())
            {
                return false;
            }
            const YAML::Node seq = sec[key];
            if (!seq || !seq.IsSequence() || seq.size() < N)
            {
                return false;
            }
            for (std::size_t i = 0; i < N; ++i)
            {
                out[i] = seq[i].as<float>();
            }
            return true;
        }
        catch (const std::exception&)
        {
            return false;
        }
    }

    /**
     * @brief 读取长度为 2 的浮点数组（如 LQR 增益 [kp, kd]）
     */
    bool ReadPair(const char* section, const char* key, float (&out)[2]) const
    {
        return ReadArray<2>(section, key, out);
    }

    /**
     * @brief 更新内存节点树中的 section.key（保留其余字段不动）
     */
    template <typename T>
    void Set(const char* section, const char* key, const T& val)
    {
        if (!root_.IsMap())
        {
            root_ = YAML::Node(YAML::NodeType::Map);
        }
        root_[section][key] = val;
    }

    /**
     * @brief 原子写回 YAML 文件（先写 .tmp 再 rename）
     */
    bool Save(const std::string& path) const
    {
        YAML::Emitter out;
        out << root_;
        if (!out.good())
        {
            DUST_LOG_ERR("yaml: emit %s failed", path.c_str());
            return false;
        }

        const std::string tmp_path = path + ".tmp";
        std::ofstream fout(tmp_path, std::ios::trunc);
        if (!fout.is_open())
        {
            DUST_LOG_ERR("yaml: cannot open %s for write", tmp_path.c_str());
            return false;
        }
        fout << out.c_str() << '\n';
        fout.close();
        if (!fout)
        {
            DUST_LOG_ERR("yaml: write failed on %s", tmp_path.c_str());
            return false;
        }
        if (std::rename(tmp_path.c_str(), path.c_str()) != 0)
        {
            DUST_LOG_ERR("yaml: rename %s -> %s failed", tmp_path.c_str(), path.c_str());
            return false;
        }
        return true;
    }

private:
    YAML::Node root_ {YAML::NodeType::Map};   // 内存 YAML 节点树
};

} // namespace init

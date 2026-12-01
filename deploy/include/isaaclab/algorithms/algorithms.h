// Copyright (c) 2025, Unitree Robotics Co., Ltd.
// All rights reserved.

#pragma once

#include "onnxruntime_cxx_api.h"
#include <iostream>
#include <mutex>
#include <unordered_map>
#include <cstring>
#include <cmath>
#include <spdlog/spdlog.h>

namespace isaaclab
{

class Algorithms
{
public:
    virtual std::vector<float> act(std::unordered_map<std::string, std::vector<float>> obs) = 0;

    virtual int64_t input_size(const std::string& name) const { return -1; }

    virtual std::vector<float> get_output(const std::string& name) { return {}; }

    std::vector<float> get_action()
    {
        std::lock_guard<std::mutex> lock(act_mtx_);
        return action;
    }
    
    std::vector<float> action;
protected:
    std::mutex act_mtx_;
};

class OrtRunner : public Algorithms
{
public:
    OrtRunner(std::string model_path)
    {
        // Init Model
        env = Ort::Env(ORT_LOGGING_LEVEL_WARNING, "onnx_model");
        session_options.SetGraphOptimizationLevel(ORT_ENABLE_EXTENDED);

        session = std::make_unique<Ort::Session>(env, model_path.c_str(), session_options);

        for (size_t i = 0; i < session->GetInputCount(); ++i) {
            Ort::TypeInfo input_type = session->GetInputTypeInfo(i);
            input_shapes.push_back(input_type.GetTensorTypeAndShapeInfo().GetShape());
            auto input_name = session->GetInputNameAllocated(i, allocator);
            input_names.push_back(input_name.release());
        }

        for (const auto& shape : input_shapes) {
            size_t size = 1;
            for (const auto& dim : shape) {
                size *= dim;
            }
            input_sizes.push_back(size);
        }

        // Get all output shapes (BM 导出的模型除动作外还输出内嵌参考动作)
        for (size_t i = 0; i < session->GetOutputCount(); ++i) {
            Ort::TypeInfo output_type = session->GetOutputTypeInfo(i);
            output_shapes.push_back(output_type.GetTensorTypeAndShapeInfo().GetShape());
            auto output_name = session->GetOutputNameAllocated(i, allocator);
            output_names.push_back(output_name.release());
        }
        for (const auto& shape : output_shapes) {
            size_t size = 1;
            for (const auto& dim : shape) {
                size *= dim;
            }
            output_sizes.push_back(size);
        }

        action.resize(output_sizes[0]);
    }

    int64_t input_size(const std::string& name) const override
    {
        for (size_t i = 0; i < input_names.size(); ++i) {
            if (name == input_names[i]) {
                return input_sizes[i];
            }
        }
        return -1;
    }

    std::vector<float> get_output(const std::string& name) override
    {
        std::lock_guard<std::mutex> lock(act_mtx_);
        auto it = output_buffer_.find(name);
        if (it == output_buffer_.end()) {
            return {};
        }
        return it->second;
    }

    std::vector<float> act(std::unordered_map<std::string, std::vector<float>> obs)
    {
        auto memory_info = Ort::MemoryInfo::CreateCpu(OrtDeviceAllocator, OrtMemTypeCPU);

        // make sure all input names are in obs
        for (const auto& name : input_names) {
            if (obs.find(name) == obs.end()) {
                throw std::runtime_error("Input name " + std::string(name) + " not found in observations.");
            }
        }

        // 长度必须与模型输入完全一致。若观测比模型短，CreateTensor 之后 onnxruntime
        // 会越界读这块内存，网络会吐出 1e9 量级的“垃圾动作”；这里直接拒发，
        // 保持上一拍动作，避免垃圾指令把机器人打飞。
        for (int i(0); i < input_names.size(); ++i) {
            const std::string name_str(input_names[i]);
            const auto it = obs.find(name_str);
            if (static_cast<int64_t>(it->second.size()) != input_sizes[i]) {
                static bool warned = false;
                if (!warned) {
                    warned = true;
                    spdlog::error("OrtRunner: observation '{}' size {} != model input {}, holding previous action",
                                  name_str, it->second.size(), input_sizes[i]);
                }
                std::lock_guard<std::mutex> lock(act_mtx_);
                return action;
            }
        }

        // Create input tensors
        std::vector<Ort::Value> input_tensors;
        for(int i(0); i<input_names.size(); ++i)
        {
            const std::string name_str(input_names[i]);
            auto& input_data = obs.at(name_str);
            auto input_tensor = Ort::Value::CreateTensor<float>(memory_info, input_data.data(), input_sizes[i], input_shapes[i].data(), input_shapes[i].size());
            input_tensors.push_back(std::move(input_tensor));
        }

        // Run the model
        auto output_tensor = session->Run(Ort::RunOptions{nullptr}, input_names.data(), input_tensors.data(), input_tensors.size(), output_names.data(), output_names.size());

        // Copy output data
        std::lock_guard<std::mutex> lock(act_mtx_);
        for (size_t i = 0; i < output_tensor.size(); ++i) {
            auto* data = output_tensor[i].GetTensorMutableData<float>();
            output_buffer_[output_names[i]].assign(data, data + output_sizes[i]);
        }

        // 非有限值保护：异常输出不写出，保持上一拍动作
        const auto& out = output_buffer_[output_names[0]];
        for (size_t i = 0; i < out.size(); ++i) {
            if (!std::isfinite(out[i])) {
                static bool warned = false;
                if (!warned) {
                    warned = true;
                    spdlog::error("OrtRunner: non-finite policy output at index {}, holding previous action", i);
                }
                return action;
            }
        }

        std::memcpy(action.data(), out.data(), output_sizes[0] * sizeof(float));
        return action;
    }

private:
    Ort::Env env;
    Ort::SessionOptions session_options;
    std::unique_ptr<Ort::Session> session;
    Ort::AllocatorWithDefaultOptions allocator;

    std::vector<const char*> input_names;
    std::vector<const char*> output_names;

    std::vector<std::vector<int64_t>> input_shapes;
    std::vector<int64_t> input_sizes;
    std::vector<std::vector<int64_t>> output_shapes;
    std::vector<int64_t> output_sizes;
    std::unordered_map<std::string, std::vector<float>> output_buffer_;
};
};
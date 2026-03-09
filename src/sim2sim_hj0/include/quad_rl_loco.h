#pragma once

#include "BaseController.h"

#include <torch/script.h>
#include <torch/torch.h>
#include <iterator>
#include <unordered_map>
#include <stdexcept>

#include "sim2sim_hj0/sim_state_provider.h"
#include "sim2sim_hj0/quad_rl_config.h"
#include "sim2sim_hj0/lpf.h"

namespace RL {
    using namespace controller;

enum class RLWalkStatus { 
    POLICY_LOAD   = 0x00,
    OBS_UPDATE    = 0x01,
    OBS_CHECK,
    POLICY_INFER,
    ACTION_UPDATE,
    ACTION_CHECK,
    OUTPUT
};

class ObsHistMatRing {
public:
  ObsHistMatRing(int dim = 0, int hist_len = 0);
  void reset(int dim, int hist_len);
  int dim()  const;
  int hist() const;
  int count()const;
  void append(const vector_t& x);   // 追加一帧（k=0 为最新）
  vector_t get_k(int k_from_latest) const; // 读取第 k 帧（k=0 最新，k=1 上一帧...）
  vector_t flatten_compact() const; // 扁平化（最旧 -> 最新），长度 = dim_ * count_
  vector_t flatten_fixed() const;   // 扁平化（最旧 -> 最新），长度固定 = dim_ * hist_len_， 未填满时，前部为 0，最后 count_ 列为有效历史
  const matrix_t& raw() const;      // 注意：raw() 返回的是环形缓冲的“物理顺序”，非时间顺序
private:
  int      dim_{0};
  int      hist_len_{0};
  int      head_{-1};   // 指向最新列；尚无数据为 -1
  int      count_{0};   // 已写入帧数（<= hist_len_）
  matrix_t buf_;        // [dim_ x hist_len_]，每列一帧
};



class QuadRLWalk : public BaseController{
public:

    QuadRLWalk(SimStateProvider* state_provider, const QuadRLConfig& config,
            uint32_t dim = ROBO_NV, double _toggle_peroid_ = 0.0, uint32_t type = CONTROL_TYPE::QuadWalkRL);
    ~QuadRLWalk();

    SimStateProvider* state_provider_;
    QuadRLConfig config_;

    RLWalkStatus ctl_status = RLWalkStatus::POLICY_LOAD;

    void ctl_init();
    void ctl_ahead_refresh(scalar_t dt);

    bool loadPolicy();
    // todo later
    
    // step 1 清除上次的输出
    void refresh();
    // step 2 更新观测值
    void obs_update_raw();        // 
    void obs_filter_func();
    void obs_clip_func();
    void obs_hist_update();
    void obs_tensor_update();
    // step 3 模型推理
    void model_infer();
    // step 4 更新动作
    void action_update_raw();     // 
    void action_filter_func();
    void action_clip_func();
    void action_hist_update();
    // step 5 输出
    void output();
    
    // 主控制循环
    void ctl_loop(double dt_);
    std::pair<bool, std::shared_ptr<BaseController>> activateNextController(std::shared_ptr<BaseController> next_ctl);
    
private:
    bool history_filled = false;
    size_t infer_count = 0;
    bool run_flag = false;
    
    void dynamic_reconfigure();
    
    std::string model_path;             // 模型路径
    torch::DeviceType device;           // 设备类型
    
    int obs_dim;
    int action_dim;
    int obs_his_length;
    int action_his_length;
    
    std::vector<std::string> kOrder;
    
    vector_t default_pos = vector_t::Zero(ALLJIT_NUM); // 初始位置

    std::unordered_map<std::string, vector_t>           obs_terms;    // 观测项map
    std::unordered_map<std::string, vector_t>           obs_clip;     // 观测值裁剪范围
    std::unordered_map<std::string, vector_t>           obs_fil_gain; // 观测值滤波增益
    std::unordered_map<std::string, filter::Vec_LowPassFilter>  obs_filter;
    vector_t obs;
    std::unordered_map<std::string, ObsHistMatRing>     obs_hist;    // 观测历史
    
    torch::Tensor obs_tensor;           // 模型输入tensor
    torch::jit::script::Module model;   // 模型
    torch::Tensor action_tensor;        // 模型输出tensor

    bool flatten_obs = true;

    std::unordered_map<std::string, vector_t>           action_terms;    // 动作项map
    std::unordered_map<std::string, vector_t>           action_clip;     // 动作裁剪范围
    std::unordered_map<std::string, vector_t>           action_fil_gain; // 动作滤波增益
    std::unordered_map<std::string, filter::Vec_LowPassFilter>  action_filter;
    std::unordered_map<std::string, scalar_t>           action_scale;    // 动作缩放比例

    vector_t action;
    std::unordered_map<std::string, ObsHistMatRing> action_hist;    // 动作历史


};





}






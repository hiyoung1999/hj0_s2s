#include "quad_rl_loco.h"

#include <algorithm>  // rotate_copy
#include <cassert>   // assert
#include <iostream>
#include <set>       // std::set

using controller::scalar_t;
using controller::vector_t;

namespace{
    inline scalar_t wrap_to_pi(scalar_t x) {
        constexpr scalar_t pi = 3.14159265358979323846;
        while (x > pi) x -= 2 * pi;
        while (x < -pi) x += 2 * pi;
        return x;
    }

    inline vector_t rpy2gravity_proj(const vector_t& rpy) {
        if (rpy.size() < 3) {
            throw std::invalid_argument("rpy2gravity_proj: rpy.size() must be >= 3");
        }

        const scalar_t half_roll  = rpy(0) * scalar_t(0.5);
        const scalar_t half_pitch = rpy(1) * scalar_t(0.5);
        const scalar_t half_yaw   = rpy(2) * scalar_t(0.5);

        const scalar_t cr = std::cos(half_roll);
        const scalar_t sr = std::sin(half_roll);
        const scalar_t cp = std::cos(half_pitch);
        const scalar_t sp = std::sin(half_pitch);
        const scalar_t cy = std::cos(half_yaw);
        const scalar_t sy = std::sin(half_yaw);

        // 四元数（与你原先公式一致）
        const scalar_t w = cr * cp * cy + sr * sp * sy;
        const scalar_t x = sr * cp * cy - cr * sp * sy;
        const scalar_t y = cr * sp * cy + sr * cp * sy;
        const scalar_t z = cr * cp * sy - sr * sp * cy;

        // v = [0, 0, -1]
        const scalar_t v_x = scalar_t(0);
        const scalar_t v_y = scalar_t(0);
        const scalar_t v_z = scalar_t(-1);

        // a = v * (2 w^2 - 1)
        const scalar_t scalar = scalar_t(2) * w * w - scalar_t(1);
        const scalar_t a_x = v_x * scalar;
        const scalar_t a_y = v_y * scalar;
        const scalar_t a_z = v_z * scalar;

        // b = 2 w (q_vec x v)
        scalar_t b_x = y * v_z - z * v_y;
        scalar_t b_y = z * v_x - x * v_z;
        scalar_t b_z = x * v_y - y * v_x;
        b_x *= scalar_t(2) * w;
        b_y *= scalar_t(2) * w;
        b_z *= scalar_t(2) * w;

        // c = 2 q_vec (q_vec · v)
        const scalar_t dot = x * v_x + y * v_y + z * v_z;
        const scalar_t c_x = scalar_t(2) * x * dot;
        const scalar_t c_y = scalar_t(2) * y * dot;
        const scalar_t c_z = scalar_t(2) * z * dot;

        vector_t g = vector_t::Zero(3);
        g(0) = a_x - b_x + c_x;
        g(1) = a_y - b_y + c_y;
        g(2) = a_z - b_z + c_z;
        return g;
    }

    // 小工具：把 Eigen 向量追加到 std::vector<float>
    static inline void append_eigen(std::vector<float>& dst, const vector_t& src) {
        dst.reserve(dst.size() + static_cast<size_t>(src.size()));
        for (int i = 0; i < src.size(); ++i) dst.push_back(static_cast<float>(src(i)));
    }

    class Tic_Toc_Timer{
    public:
        Tic_Toc_Timer() = default;
        ~Tic_Toc_Timer() = default;

        void tic(std::string name){
            start_points_[name] = std::chrono::high_resolution_clock::now();
        }
        void toc(std::string name){
            if(start_points_.find(name) == start_points_.end()){
                std::cout << "[TIMER] [" << name << "] not started." << std::endl;
                return;
            }
            end_points_[name] = std::chrono::high_resolution_clock::now();
        }
        void show(std::string name){
            if(name == "all" || name == "All" || name == "ALL")
            {
                std::cout << "[TIMER] All recorded times:" << std::endl;
                for (const auto& pair : start_points_) {
                    auto end = end_points_.find(pair.first);
                    if (end != end_points_.end()) {
                        std::cout << "  [" << pair.first << "] ";
                        auto duration = std::chrono::duration_cast<std::chrono::microseconds>(end->second - pair.second);
                        std::cout << "duration: " << duration.count() << " us";
                    }
                    else {
                        std::cout << "  [" << pair.first << "] not ended.";
                    }
                    std::cout << std::endl;
                }
                
            }
            else{
                auto start = start_points_.find(name);
                auto end = end_points_.find(name);
                if (start != start_points_.end() && end != end_points_.end()) {
                    auto duration = std::chrono::duration_cast<std::chrono::microseconds>(end->second - start->second);
                    std::cout << "[TIMER] [" << name << "] duration: " << duration.count() << " us" << std::endl;
                }
                else {
                    std::cout << "[TIMER] [" << name << "] not found." << std::endl;
                }
            }
        }
    private:
        std::unordered_map<std::string, std::chrono::high_resolution_clock::time_point> start_points_;
        std::unordered_map<std::string, std::chrono::high_resolution_clock::time_point> end_points_;
    };

    Tic_Toc_Timer ttt;
}

namespace RL {

/******************* OBS HIST *******************/
ObsHistMatRing::ObsHistMatRing(int dim, int hist_len) {
    reset(dim, hist_len);
}

void ObsHistMatRing::reset(int dim, int hist_len) {
    dim_      = dim;
    hist_len_ = hist_len;
    head_     = -1;
    count_    = 0;
    buf_.setZero(dim_, hist_len_);
}

int ObsHistMatRing::dim()  const { return dim_;      }
int ObsHistMatRing::hist() const { return hist_len_; }
int ObsHistMatRing::count()const { return count_;    }

void ObsHistMatRing::append(const vector_t& x) {
    assert(x.size() == dim_ && "ObsHistMatRing::append size mismatch");
    if (hist_len_ == 0) return;
    head_ = (head_ + 1) % hist_len_;
    buf_.col(head_) = x;
    if (count_ < hist_len_) ++count_;
}

vector_t ObsHistMatRing::get_k(int k_from_latest) const {
    // assert(k_from_latest >= 0 && k_from_latest < count_);
    const int col = (head_ - k_from_latest + hist_len_) % hist_len_;
    return buf_.col(col);
}

vector_t ObsHistMatRing::flatten_compact() const {
    vector_t out(dim_ * count_);
    if (count_ == 0) return out; // size=0
    const int start_col = (count_ == hist_len_) ? ((head_ + 1) % hist_len_) : 0; // 最旧列
    int col = start_col;
    for (int i = 0; i < count_; ++i) {
        out.segment(i * dim_, dim_) = buf_.col(col);
        col = (col + 1) % hist_len_;
    }
    return out;
}

vector_t ObsHistMatRing::flatten_fixed() const {
    vector_t out = vector_t::Zero(dim_ * hist_len_);
    if (hist_len_ == 0 || count_ == 0) return out;

    const int start_col = (count_ == hist_len_) ? ((head_ + 1) % hist_len_) : 0; // 最旧列
    int col = start_col;
    const int write_col = hist_len_ - count_; // 尾部对齐

    for (int i = 0; i < count_; ++i) {
        out.segment((write_col + i) * dim_, dim_) = buf_.col(col);
        col = (col + 1) % hist_len_;
    }
    return out;
}

const matrix_t& ObsHistMatRing::raw() const {
    return buf_;
}


/******************* QuadRLWalk *******************/
QuadRLWalk::QuadRLWalk(SimStateProvider* state_provider, const QuadRLConfig& config,
                      uint32_t dim, double _toggle_peroid_, uint32_t type)
    : BaseController(dim, _toggle_peroid_, type),
      state_provider_(state_provider),
      config_(config),
      default_pos(vector_t::Zero(ALLJIT_NUM)) {
    if (!state_provider_) {
        throw std::runtime_error("[QuadRLWalk] state_provider is null.");
    }

    this->q_out = vector_t::Zero(ROBO_NV);
    this->v_out = vector_t::Zero(ROBO_NV);
    this->tau_out = vector_t::Zero(ROBO_NV);
    this->q_incident_out   = 500 * vector_t::Ones(ALLJIT_NUM);
    this->v_incident_out   =       vector_t::Zero(ALLJIT_NUM);
    this->tau_incident_out =       vector_t::Zero(ALLJIT_NUM);

    // —— 基础参数（从 QuadRLConfig）—— //
    {
        model_path        = config_.model_path;
        obs_dim           = config_.obs_dim;
        action_dim        = config_.action_dim;
        action_his_length = config_.action_his_length;
        obs_his_length    = config_.obs_his_length;
        flatten_obs       = config_.flatten_obs;

        if (static_cast<int>(config_.default_jit_pos.size()) != action_dim) {
            throw std::runtime_error("[QuadRLWalk] RL_default_jit_pos size != action_dim");
        }
        default_pos = vector_t::Zero(action_dim);
        for (int i = 0; i < action_dim; ++i) {
            default_pos(i) = static_cast<scalar_t>(config_.default_jit_pos[i]);
        }
        this->q_out.tail(static_cast<Eigen::Index>(config_.default_jit_pos.size())) = default_pos;

        for (int i = 0; i < action_dim && 6 + i < this->kp.size(); ++i) {
            this->kp(6 + i) = static_cast<scalar_t>(config_.default_jit_kp[i]);
        }
        for (int i = 0; i < action_dim && 6 + i < this->kd.size(); ++i) {
            this->kd(6 + i) = static_cast<scalar_t>(config_.default_jit_kd[i]);
        }

        kOrder = config_.obs_terms;

        for (const auto& key : kOrder) {
            obs_terms[key] = vector_t::Zero(3);
            auto cit = config_.obs_clip.find(key);
            if (cit != config_.obs_clip.end() && cit->second.size() == 2) {
                obs_clip[key] = vector_t::Map(cit->second.data(), 2);
            }
            auto fit = config_.obs_fil_gain.find(key);
            if (fit != config_.obs_fil_gain.end() && fit->second.size() >= 2) {
                obs_fil_gain[key] = vector_t::Map(fit->second.data(), static_cast<Eigen::Index>(fit->second.size()));
            }
        }

        for (const auto& key : config_.action_terms) {
            action_terms[key] = vector_t::Zero(action_dim);
            auto cit = config_.action_clip.find(key);
            if (cit != config_.action_clip.end() && cit->second.size() == 2) {
                action_clip[key] = vector_t::Map(cit->second.data(), 2);
            }
            auto fit = config_.action_fil_gain.find(key);
            if (fit != config_.action_fil_gain.end() && fit->second.size() >= 2) {
                action_fil_gain[key] = vector_t::Map(fit->second.data(), static_cast<Eigen::Index>(fit->second.size()));
            }
            auto sit = config_.action_scale.find(key);
            if (sit != config_.action_scale.end()) {
                action_scale[key] = static_cast<scalar_t>(sit->second);
            }
        }

        for (const auto& kv : obs_fil_gain) {
            if (kv.second.size() >= 2) {
                obs_filter.try_emplace(kv.first, kv.second(0), kv.second(1));
            }
        }
        for (const auto& kv : action_fil_gain) {
            if (kv.second.size() >= 2) {
                action_filter.try_emplace(kv.first, kv.second(0), kv.second(1));
            }
        }
    }

    // —— 历史缓冲 —— //
    {
        obs_hist.clear();
        obs_hist.reserve(obs_terms.size());

        for (const auto &kv : obs_terms) {
            const std::string &key = kv.first;
            const vector_t    &val = kv.second;
            const int dim = static_cast<int>(val.size()); // 默认初始值都是3
            // 调用 ObsHistMatRing(int dim, int hist_len) 构造
            obs_hist.try_emplace(key, dim, obs_his_length);
        }
        
        // 初始化动作历史缓冲
        action_hist.clear();
        action_hist.reserve(action_terms.size());
        
        for (const auto &kv : action_terms) {
            const std::string &key = kv.first;
            const vector_t    &val = kv.second;
            const int dim = static_cast<int>(val.size());
            action_hist.try_emplace(key, dim, action_his_length);
        }
    }

    // —— 设备选择 —— //
    device = torch::kCPU;

    std::cout << "[QuadRLWalk] Initialized. device=" << (device == torch::kCUDA ? "CUDA" : "CPU")
            << ", obs_dim=" << obs_dim
            << ", action_dim=" << action_dim
            << ", obs_his_length=" << obs_his_length
            << ", action_his_length=" << action_his_length
            << std::endl;
    // 打印（可选）
    std::cout << "\n******************************** RL PARAMS ********************************\n";
    std::cout << "[obs_terms]:  ";
    for (const auto &kv : obs_terms) std::cout << "(" << kv.first << "), ";
    std::cout << "\n";
    std::cout << "  obs_clip:\n";
    for (const auto &kv : obs_clip)    std::cout << "   " << kv.first << ": [" << kv.second.transpose() << "]\n";
    std::cout << "  obs_fil_gain:\n";
    for (const auto &kv : obs_fil_gain) std::cout << "   " << kv.first << ": [" << kv.second.transpose() << "]\n";
    std::cout << "[action_terms]:  ";
    for (const auto &kv : action_terms) std::cout << "(" << kv.first << "), ";
    std::cout << "\n";
    std::cout << "  action_clip:\n";
    for (const auto &kv : action_clip) std::cout << "   " << kv.first << ": [" << kv.second.transpose() << "]\n";
    std::cout << "  action_fil_gain:\n";
    for (const auto &kv : action_fil_gain) std::cout << "   " << kv.first << ": [" << kv.second.transpose() << "]\n";
    std::cout << "  action_scale:\n";
    for (const auto &kv : action_scale) std::cout << "   " << kv.first << ": [" << kv.second << "]\n";

    std::cout << "default_pos:\n    ";
    std::cout << default_pos.transpose() << "\n";
    std::cout << "kp:\n    ";
    std::cout << this->kp.transpose() << "\n";
    std::cout << "kd:\n    ";
    std::cout << this->kd.transpose() << "\n";
    
    std::cout << "\n********************************     END   ********************************\n\n";
    // —— 加载policy —— //
    if (!loadPolicy()) {
        throw std::runtime_error("[QuadRLWalk] Failed to load policy.");
    }

    // warm up
    while(!history_filled){
        this->ctl_loop(0.02);
    }
}

QuadRLWalk::~QuadRLWalk() = default;

void QuadRLWalk::ctl_ahead_refresh(double dt_){
    (void)dt_;
    /* no-op: SimStateProvider is updated by RobotState callback, no WBC refresh needed */
}

bool QuadRLWalk::loadPolicy() {
    if (ctl_status != RLWalkStatus::POLICY_LOAD) {
        std::cerr << "[QuadRLWalk] Policy already loaded or in progress.\n";
        return false;
    }
    try {
        model = torch::jit::load(model_path, torch::Device(device));
        model.to(device);
        if (device == torch::kCUDA) {
            model.to(torch::kHalf);  // 仅 CUDA 上转半精度
        }

        model.to(torch::kHalf);  // 强制半精度
        model.eval();
        ctl_status = RLWalkStatus::OBS_UPDATE;
        std::cout << "[QuadRLWalk] Policy loaded from: " << model_path
                    << " on " << (device == torch::kCUDA ? "CUDA" : "CPU") << std::endl;
        return true;
    } 
    catch (const c10::Error &e) {
        std::cerr << "[QuadRLWalk] ERROR loading policy: " << e.what() << std::endl;
        return false;
    } 
    catch (const std::exception &e) {
        std::cerr << "[QuadRLWalk] ERROR: " << e.what() << std::endl;
        return false;
    }
}

void QuadRLWalk::dynamic_reconfigure() {
  // TODO: 可在此处按需刷新 clip/scale/gain
}

void QuadRLWalk::ctl_init(){
    this->timer = 0.0;
    this->next_controller_activated = false;            // indicate the next controller is not activated
    this->next_ctl = nullptr;                           // indicate the next controller is null
    std::cout << "[QuadRLWalk] QuadRLWalk controller initialized.\n";
}

void QuadRLWalk::refresh(){
    this->tau_out.setZero(ROBO_NV);
    this->v_out.setZero(ROBO_NV);
    this->q_out.setZero(ROBO_NV);
    this->q_out.tail(ALLJIT_NUM) = default_pos;
}

void QuadRLWalk::obs_update_raw() {
    vector_t v_world = state_provider_->get_v_world();
    vector_t q2 = state_provider_->get_q2();
    vector_t v_full = state_provider_->get_v();
    VelCmd vel_cmd_obj = state_provider_->get_vel_cmd();

    const int min_q2 = 6 + ALLJIT_NUM;
    const int min_v = 6 + ALLJIT_NUM;
    const bool state_ready = (q2.size() >= min_q2 && v_full.size() >= min_v);

    vector_t omega = v_world.segment(3, 3);
    vector_t euler = vector_t::Zero(3);
    scalar_t wrap_yaw = (q2.size() > 5) ? wrap_to_pi(q2(5)) : scalar_t(0);
    if (q2.size() >= 6) {
        euler << q2(3), q2(4), wrap_yaw;
    }
    vector_t projected_g = rpy2gravity_proj(euler);

    vector_t vel_cmd = vector_t::Zero(3);
    vel_cmd << vel_cmd_obj.aim_vx, vel_cmd_obj.aim_vy, vel_cmd_obj.aim_wz;

    vector_t jit_pos_act, jit_pos_rel, jit_vel, action_raw;
    if (state_ready) {
        jit_pos_act = q2.tail(ALLJIT_NUM);
        jit_pos_rel = jit_pos_act - default_pos;
        jit_vel = v_full.tail(ALLJIT_NUM);
        action_raw = action_hist["jit_pos"].get_k(0);
    } else {
        jit_pos_rel = vector_t::Zero(ALLJIT_NUM);
        jit_vel = vector_t::Zero(ALLJIT_NUM);
        action_raw = vector_t::Zero(ALLJIT_NUM);
    }

    if(!history_filled || !state_ready){ // 先使用0进行推理填充历史，或状态未就绪时
        omega       = vector_t::Zero(3);
        projected_g = rpy2gravity_proj(vector_t::Zero(3));
        vel_cmd     = vector_t::Zero(3);
        jit_pos_rel = vector_t::Zero(ALLJIT_NUM);
        jit_vel     = vector_t::Zero(ALLJIT_NUM);
        action_raw  = vector_t::Zero(ALLJIT_NUM);
    }

    obs_terms["omega"] = omega;
    obs_terms["projected_g"] = projected_g;
    obs_terms["vel_cmd"] = vel_cmd;
    obs_terms["jit_pos"] = jit_pos_rel;
    obs_terms["jit_vel"] = jit_vel;
    obs_terms["last_action"] = action_raw;
}

void QuadRLWalk::obs_clip_func() {
    for (auto& term : obs_terms) {
        auto clip = obs_clip.find(term.first);
        if (clip == obs_clip.end()){
            continue;
        }

        const vector_t& bound = clip->second;   // bound = [lb, hb]
        if (bound.size() != 2){
            // todo 按 N*2 维度裁剪
            continue;
        }

        const scalar_t lb = bound(0);         // 下界
        const scalar_t hb = bound(1);         // 上界
        const scalar_t lo = std::min(lb, hb); // 检查下界
        const scalar_t hi = std::max(lb, hb); // 检查上界

        // std::cout << "[DEBUG] obs_clip_func: clipping '" << term.first 
        //           << "' with bounds [" << lo << ", " << hi << "]\n";

        term.second = term.second.array().max(lo).min(hi).matrix();
    }
}

void QuadRLWalk::obs_filter_func() {
    for (auto &term : obs_terms) {
        auto it = obs_filter.find(term.first);
        if (it != obs_filter.end()) {
            term.second = it->second.filter(term.second);
        } else {
            continue; // 如果没有对应的滤波器，跳过
        }
    }
}

void QuadRLWalk::obs_hist_update(){ 
    for (auto &term : obs_terms) {
        auto hist = obs_hist.find(term.first);
        if (hist != obs_hist.end()) {
            if (hist->second.dim() != term.second.size()) {
                std::cerr << "[QuadRLWalk] obs_hist_update: dimension mismatch for '"
                          << term.first << "'. Reshape Hist Mat.\n";
                hist->second.reset(term.second.size(), obs_his_length);
            }
            hist->second.append(term.second);
        } else {
            std::cerr << "[QuadRLWalk] obs_hist_update: no history for '" << term.first << "'. Skipped.\n";
        }
    }
}

void QuadRLWalk::obs_tensor_update() {
    const int H = obs_his_length;
    std::vector<float> buf;  // 改为 float 类型
    buf.reserve(static_cast<size_t>(H * obs_dim));  // 预留容量，避免多次扩容

    for (int k = H - 1; k >= 0; --k) { // 从最旧(H-1)到最新(0)
        for (const auto& key : kOrder) {
            auto it_hist = obs_hist.find(key);
            if (it_hist != obs_hist.end()) {
                vector_t hist_data = it_hist->second.get_k(k);
                append_eigen(buf, hist_data); // 直接追加
            }
        }
    }

    // 检查
    if (static_cast<int>(buf.size()) != H * obs_dim) {
        std::cerr << "[QuadRLWalk] obs_tensor_update: buf.size()=" << buf.size()
                  << " but expected " << (H * obs_dim)
                  << ". Check obs_dim/obs_his_length/order/term dims.\n";
        exit(1);
    }

    // 构建 Torch 张量（带 batch 维度 1）
    auto option = torch::TensorOptions().dtype(torch::kFloat32);

    this->obs_tensor = torch::from_blob(buf.data(),
                                        {1, static_cast<long>(buf.size())},
                                        option)
                                        .clone()
                                        .to(device);
    // !flatten -> reshape
    if(flatten_obs == false)
        this->obs_tensor = this->obs_tensor.reshape({1, H, obs_dim});
}

void QuadRLWalk::model_infer() {
    std::vector<torch::jit::IValue> inputs;
    torch::Tensor net_in;
    net_in = obs_tensor.to(torch::kHalf);
    inputs.emplace_back(net_in);
    
    torch::jit::IValue iv = model.forward(inputs);

    torch::Tensor y;
    if (iv.isTuple()) {
        auto tup = iv.toTuple();
        // 常见导出：返回 (mean, std)；按需取你要的那个
        y = tup->elements()[0].toTensor();
    } else if (iv.isTensor()) {
        y = iv.toTensor();
    } else {
        std::cerr << "[QuadRLWalk] model_infer: invalid output ivalue type.\n";
        exit(1);
    }

    if (!y.defined()) {
        std::cerr << "[QuadRLWalk] model_infer: undefined output tensor.\n";
        exit(1);
    }

    action_tensor = y;

    if(!history_filled){
        infer_count += 1;
        std::cout << "[QuadRLWalk] warming up: " << infer_count << "\n";
        if(infer_count >= obs_his_length){
            std::cout << "[QuadRLWalk] History filled.\n";
            history_filled = true;
        }
    }
}

void QuadRLWalk::action_update_raw() {    
    torch::Tensor action_out_cpu_fp32_flat = action_tensor;
    if (action_out_cpu_fp32_flat.is_cuda()) {
        action_out_cpu_fp32_flat = action_out_cpu_fp32_flat.to(torch::kCPU);
    }
    action_out_cpu_fp32_flat = action_out_cpu_fp32_flat.contiguous()
                                                       .view({-1})
                                                       .to(torch::kFloat32);

    // 维度严格校验：不符则退出
    const int64_t output_len = action_out_cpu_fp32_flat.size(0);
    
    if (output_len != action_dim) {
        std::cerr << "[QuadRLWalk] action_update_raw: output dim mismatch. "
                  << "got " << output_len << ", expected " << action_dim << ".\n";
        std::exit(EXIT_FAILURE);
    }

    // 复制到 Eigen vector，并做 NaN/Inf 保护
    const float* out_ptr = action_out_cpu_fp32_flat.data_ptr<float>();

    vector_t action_vec(action_dim);     // 目标 Eigen 向量
    bool has_non_finite_values = false;  // 记录是否出现 NaN/Inf

    for (int i = 0; i < action_dim; ++i) {
        const float v = out_ptr[i];
        if (std::isfinite(v)) {
            action_vec(i) = static_cast<scalar_t>(v);
        } else {
            action_vec(i) = 0.0;
            has_non_finite_values = true;
        }
    }

    if (has_non_finite_values) {
        std::cerr << "[QuadRLWalk] action_update_raw: detected NaN/Inf in output, replaced with 0.\n";
    }

    // 4) action_terms 更新
    action_terms["jit_pos"] = action_vec;
}

void QuadRLWalk::action_filter_func(){
    for (auto &term : action_terms) {
        auto it = action_filter.find(term.first);
        if (it != action_filter.end()) {
            term.second = it->second.filter(term.second);
        }
    }
}

void QuadRLWalk::action_clip_func(){
    for (auto& term : action_terms) {
        auto clip = action_clip.find(term.first);
        if (clip == action_clip.end()){
            std::cerr << "[QuadRLWalk] action_clip: no clip bounds for '"
                    << term.first << "'. Skipped.\n";
            continue;
        }

        const vector_t& bound = clip->second;   // bound = [lb, hb]
        if (bound.size() != 2){
            std::cerr << "[QuadRLWalk] action_clip: bound size for '"
                    << term.first << "' is not 2. Skipped.\n";
            continue;
        }

        const scalar_t lb = bound(0);         // 下界
        const scalar_t hb = bound(1);         // 上界
        const scalar_t lo = std::min(lb, hb); // 检查下界
        const scalar_t hi = std::max(lb, hb); // 检查上界

        term.second = term.second.array().max(lo).min(hi).matrix();
    }
}

void QuadRLWalk::action_hist_update(){
    for (auto &term : action_terms) {
        auto hist = action_hist.find(term.first);
        if (hist != action_hist.end()) {
            if (hist->second.dim() != term.second.size()) {
                std::cerr << "[QuadRLWalk] action_hist_update: dimension mismatch for '"
                          << term.first << "'. Reshape Hist Mat.\n";
                hist->second.reset(term.second.size(), action_his_length);
            }
            hist->second.append(term.second);
        } else {
            std::cerr << "[QuadRLWalk] action_hist_update: no history for '" << term.first << "'. Skipped.\n";
        }
    }
}


void QuadRLWalk::output() {
    // 1) 从action_terms中取出 pos_des_rel
    this->action = action_terms["jit_pos"];

    // 2) 计算输出关节位置
    vector_t scaled_action = this->action * action_scale["jit_pos"]; // 缩放
    vector_t pos_des = default_pos + scaled_action; // 相对位置 + 默认位置

    if(history_filled)
    {
        this->q_out.tail(ALLJIT_NUM) = pos_des; // 关节位置
        this->v_out.tail(ALLJIT_NUM) = vector_t::Zero(ALLJIT_NUM);   // 速度
        this->tau_out.tail(ALLJIT_NUM) = vector_t::Zero(ALLJIT_NUM); // 力矩
    }
    else
    {
        this->q_out.tail(ALLJIT_NUM) = default_pos; // 关节位置
        this->v_out.tail(ALLJIT_NUM) = vector_t::Zero(ALLJIT_NUM);   // 速度
        this->tau_out.tail(ALLJIT_NUM) = vector_t::Zero(ALLJIT_NUM); // 力矩
    }
}


void QuadRLWalk::ctl_loop(double dt_){
    
    this->timer += dt_;

    if(this->timer >= 0.02) {
        this->run_flag = true; // 允许执行控制循环
        this->timer = 0;
    }

    if(this->run_flag) {
        // step 1 清除上次的输出
        ttt.tic("refresh");
        refresh();
        ttt.toc("refresh");

        // step 2 更新观测值
        ttt.tic("obs_update_raw");
        obs_update_raw();
        ttt.toc("obs_update_raw");

        ttt.tic("obs_filter_func");
        obs_filter_func();
        ttt.toc("obs_filter_func");

        ttt.tic("obs_clip_func");
        obs_clip_func();
        ttt.toc("obs_clip_func");

        ttt.tic("obs_hist_update");
        obs_hist_update();
        ttt.toc("obs_hist_update");

        ttt.tic("obs_tensor_update");
        obs_tensor_update();
        ttt.toc("obs_tensor_update");

        // step 3 模型推理
        ttt.tic("model_infer");
        model_infer();
        ttt.toc("model_infer");

        // step 4 更新动作
        ttt.tic("action_update_raw");
        action_update_raw();
        ttt.toc("action_update_raw");

        ttt.tic("action_filter_func");
        action_filter_func();
        ttt.toc("action_filter_func");

        ttt.tic("action_clip_func");
        action_clip_func();
        ttt.toc("action_clip_func");

        ttt.tic("action_hist_update");
        action_hist_update();
        ttt.toc("action_hist_update");
        // step 5 输出
        output();
        
        this->run_flag = false;
        // ttt.show("all");
    }
}

std::pair<bool, std::shared_ptr<BaseController>> QuadRLWalk::activateNextController(std::shared_ptr<BaseController> next_ctl){

    // except the still controller
    if(next_ctl->Type == controller::CONTROL_TYPE::Still_){
        this->next_controller_activated = true;
        this->next_ctl = next_ctl;
        return {this->next_controller_activated, this->next_ctl};
    }

    if(next_ctl->Type == CONTROL_TYPE::QuadStandQP){
        vector_t vw = state_provider_->get_v_world();
        if (vw.size() >= 2 && fabs(vw(1)) < 0.05 && fabs(vw(0)) < 0.05){
            this->next_controller_activated = true;
        }
    }

    if(next_ctl->Type != this->Type){               // remember the next controller 
        this->next_ctl = next_ctl;
    }
    return {this->next_controller_activated, this->next_ctl};
}




} // namespace RL

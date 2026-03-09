//
// Created by han on 12/10/24.
//

#include "FSM_State_NN.h"
#include "Eigen/Dense"

FSM_State_NN::FSM_State_NN(const std::shared_ptr<ControlFSMData> &control_data)
    : FSM_State(control_data, FSM_StateName::NN, "NN") {

    torch::jit::FusionStrategy bailout = {
        {torch::jit::FusionBehavior::STATIC,  0},
        {torch::jit::FusionBehavior::DYNAMIC, 0}};
    torch::jit::setFusionStrategy(bailout);


    std::cout<<torch::get_num_threads()<<std::endl;
    torch::set_num_threads(1);
    std::cout<<torch::get_num_threads()<<std::endl;

    //action_him_ = std::make_shared<torch::jit::script::Module>(torch::jit::load("actor_him.pt"));
    //encoder_him_ = std::make_shared<torch::jit::script::Module>(torch::jit::load("encoder_him.pt"));

    //action_him_->eval();
    //encoder_him_->eval();
    //torch::jit::optimize_for_inference(*action_him_);
    //torch::jit::optimize_for_inference(*encoder_him_);
    action_nn_ = std::make_shared<torch::jit::script::Module>(torch::jit::load("policy.pt"));
    action_nn_->eval();
    torch::jit::optimize_for_inference(*action_nn_);
    torch::globalContext().setUserEnabledMkldnn(true);

    ref_pos_[0] = 0.0;
    ref_pos_[1] = 0.8;
    ref_pos_[2] = -1.6;
    ref_pos_[3] = 0.0;
    ref_pos_[4] = 0.8;
    ref_pos_[5] = -1.6;
    ref_pos_[6] = 0.0;
    ref_pos_[7] = 0.8;
    ref_pos_[8] = -1.6;
    ref_pos_[9] = 0.0;
    ref_pos_[10] = 0.8;
    ref_pos_[11] = -1.6;


    //torch::jit::getProfilingMode() = false;
    //torch::set_num_threads(8);
    //torch::
    //torch::jit::setFusionStrategy({torch::jit::FusionBehavior::STATIC, 0});
    //torch::jit::setGraphExecutorOptimize(false);
}

void FSM_State_NN::onEnter() {
    // Default is to not transition
    this->next_state_name_ = this->state_name_;

    // Reset the transition data
    this->transition_data_.zero();

    this->data_->state_no_ = K_NN;
    iter_ = 0;

    for (int i=0; i!=10; ++i) {
        dreamwaq_obs obs{};
        for (float & j : obs.data) {
            j = 0.0;
        }
        obs_buffer_.push_back(obs);
    }
    time_ = 0;
    std::cout << "[CONTROL FSM] Enter into NN " << std::endl;

    algo_counter_ = 0;
    //std::cout << torch::show_config() << std::endl;

}

/**
 * Calls the functions to be executed on each control loop iteration.
 */
void FSM_State_NN::run() {
    ++iter_;
    time_ = 0.005*iter_;
    if (iter_ % 4 == 1) {
        ++algo_counter_;
        torch::NoGradGuard no_grad;

        torch::TensorOptions tensor_options = torch::TensorOptions().dtype(torch::kFloat32).requires_grad(false).device(torch::kCPU);

        // prepare data
        dreamwaq_obs new_obs{};

        // 0~2 body angular velocity
        new_obs.data[0] = static_cast<float>(data_->body_angular_velocity_[0]);
        new_obs.data[1] = static_cast<float>(data_->body_angular_velocity_[1]);
        new_obs.data[2] = static_cast<float>(data_->body_angular_velocity_[2]);
        // 3~5 gravity
        Eigen::Quaterniond tmp_quat(data_->base_orient_[0], data_->base_orient_[1], data_->base_orient_[2], data_->base_orient_[3]);
        Eigen::Matrix3d tmp_mat = tmp_quat.toRotationMatrix().transpose();
        Eigen::Vector3d gravity = tmp_mat*Eigen::Vector3d(0, 0, -1);
        new_obs.data[3] = static_cast<float>(gravity(0));
        new_obs.data[4] = static_cast<float>(gravity(1));
        new_obs.data[5] = static_cast<float>(gravity(2));

        //6~8 cmd
        new_obs.data[6] = static_cast<float>(0.5);
        new_obs.data[7] = static_cast<float>(0.0);
        new_obs.data[8] = static_cast<float>(0.0);

        //9~20 joint position error
        for (int i=0; i!=12; ++i)        {
            new_obs.data[9+i] = static_cast<float>((data_->pos_act_[i]-ref_pos_[i])*1.0);
        }

        //21~32 joint velocity
        for (int i=0; i!=12; ++i) {
            new_obs.data[21+i] = static_cast<float>(data_->vel_act_[i]);
        }
        //33~44 last action
        for (int i=0; i!=12; ++i) {
            new_obs.data[33+i] = static_cast<float>(data_->pre_action_[i]);
        }

        if (algo_counter_ < 10)
        {
            /*for (int i=0; i!=10; ++i)
            {
                obs_buffer_.pop_front();
                obs_buffer_.push_back(new_obs);
            }*/
            /*obs_buffer_.pop_front();
            obs_buffer_.push_back(new_obs);
            is_first_ = false;*/
        }
        else
        {
            obs_buffer_.pop_front();
            obs_buffer_.push_back(new_obs);
        }


        std::vector<float> input_data(450, 0.0);

        for (int i=0; i!=10; ++i)
        {
            for (int j=0; j!=45; ++j)
            {
                input_data[i*45+j] = obs_buffer_[i].data[j];
            }
        }


        torch::Tensor actor_tensor = torch::from_blob(input_data.data(), {1, 450}, tensor_options);

        actor_tensor = actor_tensor.reshape({1, 10, 45});

        //torch::Tensor action_output = action_nn_->forward({actor_tensor}).toTensor();
        torch::Tensor action_output = action_nn_->forward({actor_tensor}).toTuple()->elements()[0].toTensor();
        //encoder_tensor = encoder_tensor.to(torch::kCPU);


        for (int i=0; i!=12; ++i) {
            data_->action_[i] = action_output[0][i].item<float>();

            if (data_->action_[i] < -1) {
                data_->action_[i] = -1;
            }else if (data_->action_[i] > 1) {
                data_->action_[i] = 1;
            }
        }

        for (int i=0; i!=12;++i) {
            data_->pre_action_[i] = data_->action_[i];
            data_->nn_des_pos_[i] = (ref_pos_[i] + data_->action_[i]*0.5);
        }

    }

    for (int i = 0; i < 12; ++i) {
        if (i % 3 == 0) {
            data_->kp_[i] = 150;
            data_->kd_[i] = 4;
        } else{
            data_->kp_[i] = 200;
            data_->kd_[i] = 5;
        }
        if (algo_counter_ > 10) {
            data_->q_des_[i] = data_->nn_des_pos_[i];
        }else {
            data_->q_des_[i] = ref_pos_[i];
        }
        data_->dq_des_[i] = 0;
        data_->tau_[i] = 0.0;
    }

}


FSM_StateName FSM_State_NN::checkTransition() {
    this->next_state_name_ = this->state_name_;

    // Get the next state
    return this->next_state_name_;
}

TransitionData FSM_State_NN::transition() {
    // Switch FSM control mode

    // Finish transition
    this->transition_data_.done = true;

    // Return the transition data to the FSM
    return this->transition_data_;
}

/**
 * Cleans up the state information on exiting the state.
 */
void FSM_State_NN::onExit() {
    // Nothing to clean up when exiting
}

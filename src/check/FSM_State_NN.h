//
// Created by han on 12/10/24.
//

#ifndef FSM_STATE_NN_H
#define FSM_STATE_NN_H

#include "FSM_State.h"

#include "torch/script.h"
#include "torch/torch.h"

#include <deque>


struct dreamwaq_obs {
    float data[45];
};

struct a_obs {
    float data[12];
};

class FSM_State_NN : public FSM_State {
public:
    FSM_State_NN(const std::shared_ptr<ControlFSMData>& control_data);

    // Behavior to be carried out when entering a state
    void onEnter();

    // Run the normal behavior for the state
    void run();

    // Checks for any transition triggers
    FSM_StateName checkTransition();

    // Manages state specific transitions
    TransitionData transition();

    // Behavior to be carried out when exiting a state
    void onExit();

private:
    // Keep track of the control iterations
    int iter_ = 0;

    //std::shared_ptr<torch::jit::script::Module> action_him_;
    //std::shared_ptr<torch::jit::script::Module> encoder_him_;

    std::shared_ptr<torch::jit::script::Module> action_nn_;

    std::deque<dreamwaq_obs> obs_buffer_{};

    double time_;

    double ref_pos_[12];

    bool is_first_ = true;

    uint64_t algo_counter_ = 0;
};



#endif //FSM_STATE_NN_H

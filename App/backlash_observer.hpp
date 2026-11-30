#pragma once
#include <algorithm>
#include <cmath>

namespace ruka3 {
// Radians of the output shaft. Width is the full free travel.
class BacklashObserver {
public:
    void reset(float output, float width) {
        prediction = output;
        motor_position_ = output;
        alignment_ = 0;
        width_ = width;
        gap = width*0.5F;
        encoder_anchor_ = output;
        motor_since_anchor_ = 0;
        confirmed_side_ = 0;
        known_ = false;
        contact = 0;
        external_motion = true;
    }

    float update(float motor_delta, float encoder, float threshold) {
        motor_position_ += motor_delta;
        motor_since_anchor_ += motor_delta;
        const float observed = encoder-encoder_anchor_;
        const bool motor_moved = std::fabs(motor_since_anchor_) > threshold;
        const bool matching_motion = motor_moved && observed*motor_since_anchor_ > 0;
        float transmitted_delta = 0;

        if (!known_) {
            const float error = encoder-prediction;
            if (std::fabs(error) > threshold)
                prediction += error-std::copysign(threshold,error);
            if (std::fabs(observed) > threshold && matching_motion) {
                confirmed_side_ = motor_since_anchor_ > 0 ? 1 : -1;
                prediction = encoder;
                alignment_ = encoder-motor_position_ + confirmed_side_*width_*0.5F;
                known_ = true;
                external_motion = false;
                encoder_anchor_ = encoder;
                motor_since_anchor_ = 0;
            }
        } else {
            // This fixed motor anchor prevents repeated encoder confirmations
            // from adding the same displacement to the prediction again.
            const float lower = motor_position_+alignment_-width_*0.5F;
            const float upper = motor_position_+alignment_+width_*0.5F;
            const float previous = prediction;
            prediction = std::clamp(prediction,lower,upper);
            transmitted_delta = prediction-previous;
            if (motor_moved) external_motion = false;
            gap = std::clamp(upper-prediction,0.0F,width_);
            const float departure = std::min(threshold,width_*0.25F);
            if ((confirmed_side_ > 0 && width_-gap > departure) ||
                (confirmed_side_ < 0 && gap > departure)) confirmed_side_ = 0;
            if (std::fabs(observed) > threshold) {
                const int side = motor_since_anchor_ > 0 ? 1 : -1;
                const bool at_flank = side > 0 ? width_-gap <= threshold : gap <= threshold;
                if (matching_motion && at_flank) {
                    confirmed_side_ = side;
                } else if (!motor_moved) {
                    // An externally displaced output may move within the gap.
                    // This measurement adjustment does not enter motor velocity.
                    prediction = std::clamp(encoder,lower,upper);
                    external_motion = true;
                    confirmed_side_ = 0;
                }
                encoder_anchor_ = encoder;
                motor_since_anchor_ = 0;
            }
        }
        if (known_) {
            gap = std::clamp(motor_position_+alignment_+width_*0.5F-prediction,0.0F,width_);
        }
        contact = !known_ ? 0 : confirmed_side_ != 0 ? confirmed_side_ : 2;
        return transmitted_delta;
    }

    float prediction{};
    float gap{};
    bool external_motion{};
    int contact{}; // 0 unknown, -1/+1 confirmed flank, 2 clearance/unconfirmed.
private:
    float width_{};
    float encoder_anchor_{};
    float motor_since_anchor_{};
    float motor_position_{};
    float alignment_{};
    bool known_{};
    int confirmed_side_{};
};
}

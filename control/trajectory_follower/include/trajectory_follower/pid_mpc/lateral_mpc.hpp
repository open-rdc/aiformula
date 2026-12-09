#pragma once

#include <array>
#include <deque>
#include <vector>

namespace trajectory_follower
{

struct LateralMpcParams
{
    double wheelbase;
    double understeer_gradient;  // K_us [s^2/m]: 実効ホイールベース L + K_us·V² (速いほど曲がりにくい)
    double steer_tau;
    double steer_limit;
    double weight_lat_error;
    double weight_heading_error;
    double weight_steering_input;
    double weight_steer_rate;
    double weight_terminal_lat_error;
    double weight_terminal_heading_error;
    int horizon;
    double prediction_dt;
    double min_predict_speed;
    double input_delay;
    double control_dt;
    double curvature_smoothing_m;
};

struct LateralMpcDebug
{
    double e_y;
    double e_yaw;
    double curvature;
    double curvature_smoothed;
    double steer_measured;
    double steer_predicted;
    double steer_raw;
    double steer_cmd;
};

struct TrackingError
{
    double e_y;
    double e_yaw;
    int nearest;
};

// path_xy は base_link 座標
TrackingError computeTrackingError(
    const std::vector<std::array<double, 2>> & path_xy,
    const std::vector<double> & curvatures);

class LateralMpc
{
public:
    void configure(const LateralMpcParams & params);

    double computeSteering(
        const std::vector<std::array<double, 2>> & path_xy,
        const std::vector<double> & curvatures,
        double v);

    void reset();

    void setMeasuredSteer(double steer);

    double previousSteer() const { return prev_steer_; }

    const LateralMpcDebug & debug() const { return debug_; }

private:
    LateralMpcParams params_{};
    double prev_steer_ = 0.0;
    double steer_state_ = 0.0;
    std::deque<double> command_history_;
    LateralMpcDebug debug_{};
};

}

// Contrôleur de vol MPC "radiocommande" : n'utilise QUE l'IMU (comme le PID et le LQR).
//
//  Même interface que pid_controller et lqr_controller :
//   /cmd_vel   (Twist, sticks dans [-1, 1]) : linear.x avant, linear.y gauche, linear.z gaz, angular.z yaw
//   /drone/arm (Bool)                       : armer / désarmer
//   /imu       (Imu)                        : seule mesure utilisée par la commande
//   /quadrotor/rotors_cmd (Float64MultiArray) : vitesse des 4 rotors (rad/s)
//   /drone/state          (Float64MultiArray) : [vx vy vz estimées, roll, pitch, yaw, poussée, en_vol]
//   /mpc/diagnostics      (Float64MultiArray) : [temps QP (ms), itérations, convergé, inclinaison
//                                                prévue max (rad), d_av, d_g, d_z (m/s^2)]
//
//  Chaîne : IMU -> vitesse intégrée -> filtre de Kalman (état + perturbations) -> point d'équilibre
//  -> MPC (QP sous contraintes résolu par ADMM, horizon 1 s) -> mixer -> rotors.
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <algorithm>
#include <chrono>
#include <cmath>

#include "mpc_controller/mpc_pipeline.hpp"

class MpcControllerNode : public rclcpp::Node {
public:
    MpcControllerNode() : Node("drone_controller") {
        // --- Drone ---
        declare_parameter("mass", 1.62);
        declare_parameter("max_omega", 1100.0);
        declare_parameter("control_dt", 1.0 / 60.0);
        declare_parameter("delay_steps", 1);   // retard d'actionnement compensé (périodes)
        // --- MPC ---
        declare_parameter("mpc.horizon", 20);
        declare_parameter("mpc.dt", 0.05);
        // Q et R (règle de Bryson)
        declare_parameter("bryson.v_h", 0.15);
        declare_parameter("bryson.v_z", 0.3);
        declare_parameter("bryson.angle", 0.3);
        declare_parameter("bryson.yaw", 0.1);
        declare_parameter("bryson.rate_rp", 1.5);
        declare_parameter("bryson.rate_yaw", 1.0);
        declare_parameter("bryson.xi", 0.3);
        declare_parameter("bryson.thrust", 6.0);
        declare_parameter("bryson.tau_rp", 0.8);
        declare_parameter("bryson.tau_yaw", 0.15);
        // Contraintes
        declare_parameter("max_tilt", 0.45);
        declare_parameter("tilt_margin", 0.04);   // rad, marge : le QP vise max_tilt - tilt_margin
        declare_parameter("thrust_min", 4.0);
        declare_parameter("thrust_max", 33.0);
        declare_parameter("tau_rp_max", 1.5);
        declare_parameter("tau_yaw_max", 0.3);
        // Estimateur (écarts-types)
        declare_parameter("kalman.q_v", 0.01);
        declare_parameter("kalman.q_angle", 1e-3);
        declare_parameter("kalman.q_rate", 0.01);
        declare_parameter("kalman.q_d", 0.03);
        declare_parameter("kalman.r_v", 0.01);
        declare_parameter("kalman.r_angle", 1e-3);
        declare_parameter("kalman.r_rate", 0.01);
        // Optimiseur
        declare_parameter("admm.rho", 1.0);
        declare_parameter("admm.max_iter", 1000);
        // --- Pilotage (identique au PID et au LQR) ---
        declare_parameter("vh_max", 2.0);
        declare_parameter("vz_max", 1.5);
        declare_parameter("yaw_rate_max", 1.0);
        declare_parameter("vel_leak_tau", 0.0);
        declare_parameter("idle_ratio", 0.2);
        declare_parameter("cmd_timeout", 0.5);
        declare_parameter("auto_arm", false);
        declare_parameter("isaac_imu_fix", true);

        load_params();
        param_cb_ = add_on_set_parameters_callback([this](const std::vector<rclcpp::Parameter>&) {
            rcl_interfaces::msg::SetParametersResult r;
            r.successful = true;
            params_dirty_ = true;
            return r;
        });

        motor_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>("/quadrotor/rotors_cmd", 10);
        state_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>("/drone/state", 10);
        diag_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>("/mpc/diagnostics", 10);
        imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
            "/imu", rclcpp::SensorDataQoS(),
            [this](sensor_msgs::msg::Imu::SharedPtr m) { imu_callback(m); });
        cmd_sub_ = create_subscription<geometry_msgs::msg::Twist>(
            "/cmd_vel", 10, [this](geometry_msgs::msg::Twist::SharedPtr m) {
                stick_fwd_ = std::clamp(m->linear.x, -1.0, 1.0);
                stick_left_ = std::clamp(m->linear.y, -1.0, 1.0);
                stick_thr_ = std::clamp(m->linear.z, -1.0, 1.0);
                stick_yaw_ = std::clamp(m->angular.z, -1.0, 1.0);
                last_cmd_ = now_steady();
            });
        arm_sub_ = create_subscription<std_msgs::msg::Bool>(
            "/drone/arm", 10, [this](std_msgs::msg::Bool::SharedPtr m) { set_armed(m->data); });

        if (get_parameter("auto_arm").as_bool()) set_armed(true);
        RCLCPP_INFO(get_logger(), "Contrôleur MPC prêt (IMU seule). Armer : /drone/arm true");
    }

private:
    double now_steady() const {
        return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch())
            .count();
    }
    double gp(const char* n) { return get_parameter(n).as_double(); }

    void load_params() {
        lqr::DroneParams p;
        p.mass = gp("mass");
        p.max_omega = gp("max_omega");
        mpc::MpcSettings s;
        s.horizon = static_cast<int>(get_parameter("mpc.horizon").as_int());
        s.dt = gp("mpc.dt");
        s.weights.v_h = gp("bryson.v_h");
        s.weights.v_z = gp("bryson.v_z");
        s.weights.angle = gp("bryson.angle");
        s.weights.yaw = gp("bryson.yaw");
        s.weights.rate_rp = gp("bryson.rate_rp");
        s.weights.rate_yaw = gp("bryson.rate_yaw");
        s.weights.xi = gp("bryson.xi");
        s.weights.thrust = gp("bryson.thrust");
        s.weights.tau_rp = gp("bryson.tau_rp");
        s.weights.tau_yaw = gp("bryson.tau_yaw");
        // Marge : le modèle linéaire sous-estime un peu l'inclinaison réelle (dynamique non modélisée)
        s.tilt_max = gp("max_tilt") - gp("tilt_margin");
        s.thrust_min = gp("thrust_min");
        s.thrust_max = gp("thrust_max");
        s.tau_rp_max = gp("tau_rp_max");
        s.tau_yaw_max = gp("tau_yaw_max");
        s.admm.rho = gp("admm.rho");
        s.admm.max_iter = static_cast<int>(get_parameter("admm.max_iter").as_int());
        mpc::KalmanNoise n;
        n.q_v = gp("kalman.q_v");
        n.q_angle = gp("kalman.q_angle");
        n.q_rate = gp("kalman.q_rate");
        n.q_d = gp("kalman.q_d");
        n.r_v = gp("kalman.r_v");
        n.r_angle = gp("kalman.r_angle");
        n.r_rate = gp("kalman.r_rate");

        const auto t0 = std::chrono::steady_clock::now();
        pipeline_.configure(p, s, n, gp("control_dt"),
                            static_cast<int>(get_parameter("delay_steps").as_int()));
        const double ms =
            std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
        params_ = p;
        vh_max_ = gp("vh_max");
        vz_max_ = gp("vz_max");
        yaw_rate_max_ = gp("yaw_rate_max");
        leak_tau_ = gp("vel_leak_tau");
        idle_ratio_ = gp("idle_ratio");
        cmd_timeout_ = gp("cmd_timeout");
        isaac_imu_fix_ = get_parameter("isaac_imu_fix").as_bool();
        params_dirty_ = false;
        RCLCPP_INFO(get_logger(),
                    "MPC configuré en %.1f ms : horizon %d x %.3f s = %.2f s, %d variables, "
                    "inclinaison <= %.2f rad, Kalman %d it.",
                    ms, s.horizon, s.dt, s.horizon * s.dt, 4 * s.horizon, s.tilt_max,
                    pipeline_.kalman().riccati_iterations());
    }

    void set_armed(bool a) {
        if (a == armed_) return;
        armed_ = a;
        flying_ = false;
        reset_states();
        RCLCPP_INFO(get_logger(), armed_ ? "ARMÉ" : "DÉSARMÉ");
    }

    void reset_states() {
        pipeline_.reset();
        vel_ = tf2::Vector3(0, 0, 0);
        yaw_des_ = meas_.psi;
        descend_still_time_ = 0.0;
    }

    void publish_omega(const std::array<double, 4>& w) {
        std_msgs::msg::Float64MultiArray m;
        m.data = {w[0], w[1], w[2], w[3]};
        motor_pub_->publish(m);
    }

    void publish_state(double thrust) {
        std_msgs::msg::Float64MultiArray s;
        s.data = {vel_.x(), vel_.y(), vel_.z(), meas_.phi, meas_.theta, meas_.psi, thrust,
                  flying_ ? 1.0 : 0.0};
        state_pub_->publish(s);
    }

    void imu_callback(const sensor_msgs::msg::Imu::SharedPtr msg) {
        if (params_dirty_) load_params();
        constexpr double G = 9.81;

        tf2::Quaternion q(msg->orientation.x, msg->orientation.y, msg->orientation.z,
                          msg->orientation.w);
        q.normalize();
        const tf2::Matrix3x3 R(q);
        R.getRPY(meas_.phi, meas_.theta, meas_.psi);
        meas_.p = msg->angular_velocity.x;
        meas_.q = msg->angular_velocity.y;
        meas_.r = msg->angular_velocity.z;

        const double t = rclcpp::Time(msg->header.stamp).seconds();
        const double dt = t - last_t_;
        last_t_ = t;
        if (dt <= 1e-6 || dt > 0.2) {
            prev_R_ = R;
            reset_states();
            if (!armed_) publish_omega({0, 0, 0, 0});
            return;
        }
        if (now_steady() - last_cmd_ > cmd_timeout_) {
            stick_fwd_ = stick_left_ = stick_thr_ = stick_yaw_ = 0.0;
        }
        const tf2::Matrix3x3 R_prev = prev_R_;
        prev_R_ = R;

        if (!armed_) {
            yaw_des_ = meas_.psi;
            publish_omega({0, 0, 0, 0});
            return;
        }

        if (!flying_) {
            reset_states();
            if (stick_thr_ > 0.3) {
                flying_ = true;
                RCLCPP_INFO(get_logger(), "DÉCOLLAGE");
            }
            meas_.v_world.setZero();
            const auto o = pipeline_.ground(meas_, idle_ratio_ * params_.mass * G);
            publish_omega(o.omega);
            publish_state(o.thrust);
            return;
        }

        // ---- Vitesse intégrée à partir de l'accéléromètre (identique au PID et au LQR) ----
        const tf2::Vector3 f_body(msg->linear_acceleration.x, msg->linear_acceleration.y,
                                  msg->linear_acceleration.z);
        if (isaac_imu_fix_) {
            tf2::Vector3 vb = R_prev.transpose() * vel_;
            vb += (f_body - R.transpose() * tf2::Vector3(0, 0, G)) * dt;
            vel_ = R * vb;
        } else {
            vel_ += (R * f_body - tf2::Vector3(0, 0, G)) * dt;
        }
        if (leak_tau_ > 0.0) vel_ -= vel_ * (dt / leak_tau_);
        const double vh_lim = vh_max_ + 1.5, vz_lim = vz_max_ + 1.5;
        vel_.setX(std::clamp(vel_.x(), -vh_lim, vh_lim));
        vel_.setY(std::clamp(vel_.y(), -vh_lim, vh_lim));
        vel_.setZ(std::clamp(vel_.z(), -vz_lim, vz_lim));
        meas_.v_world = Eigen::Vector3d(vel_.x(), vel_.y(), vel_.z());

        // ---- Référence issue des sticks ----
        lqr::Reference ref;
        ref.v_av = stick_fwd_ * vh_max_;
        ref.v_g = stick_left_ * vh_max_;
        ref.v_z = stick_thr_ * vz_max_;
        ref.freeze_integral = std::fabs(stick_thr_) >= 0.05;
        ref.r = stick_yaw_ * yaw_rate_max_;
        if (std::fabs(stick_yaw_) > 0.05) yaw_des_ = meas_.psi;
        ref.psi = yaw_des_;

        if (stick_thr_ < -0.3 && std::fabs(vel_.z()) < 0.15) {
            descend_still_time_ += dt;
            if (descend_still_time_ > 1.0) {
                flying_ = false;
                RCLCPP_INFO(get_logger(), "POSÉ");
            }
        } else {
            descend_still_time_ = 0.0;
        }

        const auto t0 = std::chrono::steady_clock::now();
        const auto o = pipeline_.step(meas_, ref, dt);
        const double ms =
            std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
        publish_omega(o.omega);
        publish_state(o.thrust);

        std_msgs::msg::Float64MultiArray d;
        d.data = {ms, double(o.mpc.qp.iterations), o.mpc.qp.converged ? 1.0 : 0.0,
                  o.mpc.predicted_max_tilt, o.disturbance(0), o.disturbance(1), o.disturbance(2)};
        diag_pub_->publish(d);
    }

    mpc::MpcPipeline pipeline_;
    lqr::DroneParams params_;
    lqr::Measurement meas_;
    tf2::Vector3 vel_{0, 0, 0};
    tf2::Matrix3x3 prev_R_ = tf2::Matrix3x3::getIdentity();
    bool armed_ = false, flying_ = false, params_dirty_ = false, isaac_imu_fix_ = true;
    double last_t_ = 0.0, last_cmd_ = 0.0;
    double stick_fwd_ = 0, stick_left_ = 0, stick_thr_ = 0, stick_yaw_ = 0;
    double yaw_des_ = 0.0, descend_still_time_ = 0.0;
    double vh_max_ = 2.0, vz_max_ = 1.5, yaw_rate_max_ = 1.0, leak_tau_ = 0.0;
    double idle_ratio_ = 0.2, cmd_timeout_ = 0.5;

    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr motor_pub_, state_pub_, diag_pub_;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr arm_sub_;
    rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<MpcControllerNode>());
    rclcpp::shutdown();
    return 0;
}

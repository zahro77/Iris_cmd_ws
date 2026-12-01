// Contrôleur de vol LQR "radiocommande" : n'utilise QUE l'IMU (comme le PID).
//
//  Même interface que pid_controller :
//   /cmd_vel   (Twist, sticks dans [-1, 1]) : linear.x avant, linear.y gauche, linear.z gaz, angular.z yaw
//   /drone/arm (Bool)                       : armer / désarmer
//   /imu       (Imu)                        : seule mesure utilisée par la commande
//   /quadrotor/rotors_cmd (Float64MultiArray) : vitesse des 4 rotors (rad/s)
//   /drone/state          (Float64MultiArray) : [vx vy vz estimées, roll, pitch, yaw, poussée, en_vol]
//  Stick relâché = vitesse désirée nulle et cap tenu : le drone reste stationnaire.
//
//  Commande : u = -K (x - x_ref), K calculé par LQR discret sur le modèle linéarisé au
//  stationnaire (voir drone_model.hpp et lqr.hpp). Q et R par la règle de Bryson (paramètres bryson.*).
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <algorithm>
#include <cmath>
#include <sstream>

#include "lqr_controller/lqr_controller.hpp"

class LqrControllerNode : public rclcpp::Node {
public:
    LqrControllerNode() : Node("drone_controller") {
        // --- Drone ---
        declare_parameter("mass", 1.62);
        declare_parameter("max_omega", 1100.0);
        declare_parameter("control_dt", 1.0 / 60.0);   // pas de calcul du LQR discret (= IMU)
        // --- Q et R (règle de Bryson : écarts / efforts maximaux acceptables) ---
        declare_parameter("bryson.v_h", 0.25);
        declare_parameter("bryson.v_z", 0.3);
        declare_parameter("bryson.angle", 0.25);
        declare_parameter("bryson.yaw", 0.1);
        declare_parameter("bryson.rate_rp", 1.5);
        declare_parameter("bryson.rate_yaw", 1.0);
        declare_parameter("bryson.xi", 0.3);
        declare_parameter("bryson.thrust", 6.0);
        declare_parameter("bryson.tau_rp", 0.8);
        declare_parameter("bryson.tau_yaw", 0.15);
        // --- Pilotage (identique au PID) ---
        declare_parameter("vh_max", 2.0);
        declare_parameter("vz_max", 1.5);
        declare_parameter("yaw_rate_max", 1.0);
        declare_parameter("vel_err_clip", 1.5);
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
        RCLCPP_INFO(get_logger(), "Contrôleur LQR prêt (IMU seule). Armer : /drone/arm true");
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
        lqr::BrysonLimits b;
        b.v_h = gp("bryson.v_h");
        b.v_z = gp("bryson.v_z");
        b.angle = gp("bryson.angle");
        b.yaw = gp("bryson.yaw");
        b.rate_rp = gp("bryson.rate_rp");
        b.rate_yaw = gp("bryson.rate_yaw");
        b.xi = gp("bryson.xi");
        b.thrust = gp("bryson.thrust");
        b.tau_rp = gp("bryson.tau_rp");
        b.tau_yaw = gp("bryson.tau_yaw");
        ctrl_.configure(p, b, gp("control_dt"));
        ctrl_.set_vel_error_clip(gp("vel_err_clip"));
        params_ = p;
        vh_max_ = gp("vh_max");
        vz_max_ = gp("vz_max");
        yaw_rate_max_ = gp("yaw_rate_max");
        leak_tau_ = gp("vel_leak_tau");
        idle_ratio_ = gp("idle_ratio");
        cmd_timeout_ = gp("cmd_timeout");
        isaac_imu_fix_ = get_parameter("isaac_imu_fix").as_bool();
        params_dirty_ = false;
        log_gains();
    }

    void log_gains() {
        const auto& r = ctrl_.result();
        std::ostringstream os;
        os << "LQR : Riccati " << (r.converged ? "convergé" : "NON convergé") << " (" << r.iterations
           << " it.), |pôle| max = " << r.max_pole_modulus
           << (r.max_pole_modulus < 1.0 ? " -> stable" : " -> INSTABLE") << "\nK =\n"
           << r.K.format(Eigen::IOFormat(4, 0, " ", "\n", "  [", "]"));
        if (r.max_pole_modulus < 1.0 && r.converged) RCLCPP_INFO(get_logger(), "%s", os.str().c_str());
        else RCLCPP_ERROR(get_logger(), "%s", os.str().c_str());
    }

    void set_armed(bool a) {
        if (a == armed_) return;
        armed_ = a;
        flying_ = false;
        reset_states();
        RCLCPP_INFO(get_logger(), armed_ ? "ARMÉ" : "DÉSARMÉ");
    }

    void reset_states() {
        ctrl_.reset();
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

        // ---- Mesures IMU : orientation, gyro ----
        tf2::Quaternion q(msg->orientation.x, msg->orientation.y, msg->orientation.z,
                          msg->orientation.w);
        q.normalize();
        const tf2::Matrix3x3 R(q);
        R.getRPY(meas_.phi, meas_.theta, meas_.psi);
        meas_.p = msg->angular_velocity.x;
        meas_.q = msg->angular_velocity.y;
        meas_.r = msg->angular_velocity.z;

        // ---- Pas de temps (temps de simulation) ----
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
            // Au sol, armé : ralenti, attitude régulée, estimation remise à zéro
            reset_states();
            if (stick_thr_ > 0.3) {
                flying_ = true;
                RCLCPP_INFO(get_logger(), "DÉCOLLAGE");
            }
            meas_.v_world.setZero();
            const auto c = ctrl_.compute_ground(meas_, idle_ratio_ * params_.mass * G);
            publish_omega(c.omega);
            publish_state(c.thrust);
            return;
        }

        // ---- Estimation de vitesse par l'accéléromètre (identique au PID) ----
        const tf2::Vector3 f_body(msg->linear_acceleration.x, msg->linear_acceleration.y,
                                  msg->linear_acceleration.z);
        if (isaac_imu_fix_) {
            // IMU d'Isaac : f = (v_body(t) - v_body(t-1)) / dt + R^T g -> intégration en repère body
            tf2::Vector3 vb = R_prev.transpose() * vel_;
            vb += (f_body - R.transpose() * tf2::Vector3(0, 0, G)) * dt;
            vel_ = R * vb;
        } else {
            vel_ += (R * f_body - tf2::Vector3(0, 0, G)) * dt;  // vrai accéléromètre
        }
        if (leak_tau_ > 0.0) vel_ -= vel_ * (dt / leak_tau_);
        const double vh_lim = vh_max_ + 1.5, vz_lim = vz_max_ + 1.5;
        vel_.setX(std::clamp(vel_.x(), -vh_lim, vh_lim));
        vel_.setY(std::clamp(vel_.y(), -vh_lim, vh_lim));
        vel_.setZ(std::clamp(vel_.z(), -vz_lim, vz_lim));
        meas_.v_world = Eigen::Vector3d(vel_.x(), vel_.y(), vel_.z());

        // ---- Référence issue des sticks (même logique que le PID) ----
        lqr::Reference ref;
        ref.v_av = stick_fwd_ * vh_max_;
        ref.v_g = stick_left_ * vh_max_;
        ref.v_z = stick_thr_ * vz_max_;
        ref.freeze_integral = std::fabs(stick_thr_) >= 0.05;
        ref.r = stick_yaw_ * yaw_rate_max_;
        if (std::fabs(stick_yaw_) > 0.05) yaw_des_ = meas_.psi;  // le cap suit tant qu'on tourne
        ref.psi = yaw_des_;

        // ---- Atterrissage : on descend mais on ne bouge plus -> au sol ----
        if (stick_thr_ < -0.3 && std::fabs(vel_.z()) < 0.15) {
            descend_still_time_ += dt;
            if (descend_still_time_ > 1.0) {
                flying_ = false;
                RCLCPP_INFO(get_logger(), "POSÉ");
            }
        } else {
            descend_still_time_ = 0.0;
        }

        const auto c = ctrl_.compute(meas_, ref, dt);
        publish_omega(c.omega);
        publish_state(c.thrust);
    }

    lqr::LqrController ctrl_;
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

    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr motor_pub_, state_pub_;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr arm_sub_;
    rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<LqrControllerNode>());
    rclcpp::shutdown();
    return 0;
}
